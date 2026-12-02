#include "rkolib/core/method.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <numeric>
#include <ranges>
#include <span>
#include <sstream>
#include <stdexcept>

#include <omp.h>
#include <yaml-cpp/yaml.h>

#include "rkolib/core/solver.hpp"

namespace rkolib::core {

// -----------------------------------------------------------------------------
// General Utilities
// -----------------------------------------------------------------------------

bool sortByFitness(const TSol &lhs, const TSol &rhs) {
  return lhs.ofv < rhs.ofv;
}

double randomico(double min, double max) {
  std::uniform_real_distribution dist(min, max);
  return dist(SOLVER_RNG);
}

int irandomico(int min, int max) {
  std::uniform_int_distribution dist(min, max);
  return dist(SOLVER_RNG);
}

double get_time_in_seconds() {
#if defined(_WIN32) || defined(_WIN64)
  LARGE_INTEGER frequency;
  LARGE_INTEGER timeCur;
  QueryPerformanceFrequency(&frequency);
  QueryPerformanceCounter(&timeCur);
  return static_cast<double>(timeCur.QuadPart) / frequency.QuadPart;
#else
  struct timespec timeCur;
  clock_gettime(CLOCK_MONOTONIC, &timeCur);
  return timeCur.tv_sec + timeCur.tv_nsec / 1e9;
#endif
}

// -----------------------------------------------------------------------------
// Solution & Pool Management
// -----------------------------------------------------------------------------

void CreateInitialSolutions(TSol &s, const int n) {
  s.rk.resize(n);
  // create a random-key solution
  for (int j = 0; j < n; j++) {
    s.rk[j] = randomico(0, 1); // random value between [0,1)
  }
}

void CreatePoolSolutions(rkolib::RkoSolver &solver, const int sizePool) {

  // 1. Definição Dinâmica do Tamanho do Pool
  int actualSizePool = sizePool;
  if (solver.getNumObjectives() > 1) { 
      actualSizePool = sizePool * 2;
  }

  #pragma omp critical(pool_lock)
  {
    auto &ctx = SolverContext::instance();
    if (ctx.getPool().size() != (size_t)actualSizePool) {
      ctx.initializePool(actualSizePool);
    }

    // Pass 1: Decode solutions to initialize random keys and establish consolidated reference points (ideal/nadir)
    for (int i = 0; i < actualSizePool; i++) {
      CreateInitialSolutions(SOLVER_POOL[i], solver.getProblemDimension());
      solver.decodeSolution(SOLVER_POOL[i]);
    }

    // Pass 2: Re-scalarize all pool solutions using the consolidated ideal/nadir reference points
    for (int i = 0; i < actualSizePool; i++) {
      solver.decodeSolution(SOLVER_POOL[i]);
      SOLVER_POOL[i].best_time = std::max(0.0, get_time_in_seconds() - ctx.getRunStartTime());
      SOLVER_POOL[i].nameMH = "Init";
    }

    // sort SOLVER_POOL in increasing order of fitness
    std::ranges::sort(SOLVER_POOL.begin(), SOLVER_POOL.begin() + actualSizePool,
                      sortByFitness);

    // verify if similar solutions exist in the SOLVER_POOL
    int clone = 0;
    // Note: original reverse loop maintained, but check if actualSizePool <=
    // SOLVER_POOL.size()
    for (int i = actualSizePool - 1; i > 0; i--) {
      if (std::abs(SOLVER_POOL[i].ofv - SOLVER_POOL[i - 1].ofv) <
          1e-9) { // Safe double comparison
        for (int j = 0; j < 0.2 * solver.getProblemDimension(); j++) {
          int pos = irandomico(0, solver.getProblemDimension() - 1);
          SOLVER_POOL[i].rk[pos] = randomico(0, 1);
        }
        solver.decodeSolution(SOLVER_POOL[i]);
        clone = 1;
      }
    }

    // sort SOLVER_POOL again if clones were mutated
    if (clone) {
      for (int i = 0; i < actualSizePool; i++) {
        solver.decodeSolution(SOLVER_POOL[i]);
      }
      std::ranges::sort(SOLVER_POOL.begin(),
                        SOLVER_POOL.begin() + actualSizePool, sortByFitness);
    }
  }
}

// Return a value between -1.0 and 1.0. The higher, the more similar the vectors are.
[[nodiscard]] inline double CosineSimilarity(std::span<const double> a,
                                             std::span<const double> b) {
    double dot = 0.0;
    double norm_a = 0.0;
    double norm_b = 0.0;

    // Both vectors share the same problem dimension.
    const size_t len = std::min(a.size(), b.size());
    for (size_t i = 0; i < len; ++i) {
        dot += a[i] * b[i];
        norm_a += a[i] * a[i];
        norm_b += b[i] * b[i];
    }

    if (norm_a == 0.0 || norm_b == 0.0) return 0.0;
    return dot / (std::sqrt(norm_a) * std::sqrt(norm_b));
}



namespace {

[[nodiscard]] bool IsExactClone(const TSol &pool_sol, const TSol &candidate) {
  for (size_t k = 0; k < candidate.objs.size(); ++k) {
    if (std::abs(pool_sol.objs[k] - candidate.objs[k]) > 1e-9) {
      return false;
    }
  }
  return true;
}

[[nodiscard]] bool Dominates(const TSol &pool_sol, const TSol &candidate) {
  bool strictly_better = false;
  for (size_t k = 0; k < candidate.objs.size(); ++k) {
    if (pool_sol.objs[k] > candidate.objs[k] + 1e-9) {
      return false;
    }
    if (pool_sol.objs[k] < candidate.objs[k] - 1e-9) {
      strictly_better = true;
    }
  }
  return strictly_better;
}

[[nodiscard]] bool IsDuplicateOrDominated(const TSol &candidate,
                                          std::span<const TSol> pool,
                                          bool is_mo) {
  for (const auto &pool_sol : pool) {
    if (!is_mo) {
      if (std::abs(pool_sol.ofv - candidate.ofv) < 1e-9) {
        return true;
      }
      continue;
    }
    if (IsExactClone(pool_sol, candidate) || Dominates(pool_sol, candidate)) {
      return true;
    }
  }
  return false;
}

} // namespace

void UpdatePoolSolutions(core::TSol s, std::string_view mh, const int debug, int updateMethod) {
  #pragma omp critical(pool_lock)
  {
    const auto pool_size = static_cast<int>(SOLVER_POOL.size());
    
    // REGRA OPENMP: Só executa se o pool for maior que 0 (Sem 'return' antecipado)
    if (pool_size > 0) {
        const bool is_mo = s.objs.size() > 1;

        // ====================================================================
        // FILTRO GLOBAL: Guardião de Clones e Dominância Restrita
        // ====================================================================
        // REGRA OPENMP: Só procede se a solução passou nos filtros
        if (!IsDuplicateOrDominated(s, SOLVER_POOL, is_mo)) {
            
            // Atualiza metadados da nova solução
            s.best_time = std::max(0.0, get_time_in_seconds() - SolverContext::instance().getRunStartTime());
            s.nameMH = mh;

            // ====================================================================
            // POLICY 0: TACTICAL REPLACEMENT (COSINE) OR SINGLE-OBJECTIVE
            // ====================================================================
            if (updateMethod == 0 || !is_mo) { 
                if (s.ofv < SOLVER_POOL.back().ofv) {
                    bool new_best = (s.ofv < SOLVER_POOL[0].ofv);
                    int start_idx = std::max(1, pool_size / 2); 
                    int target_idx = pool_size - 1; 
                    double max_sim = -2.0;          

                    for (int i = start_idx; i < pool_size; i++) {
                        if (SOLVER_POOL[i].ofv > s.ofv) {
                            double sim = rkolib::core::CosineSimilarity(s.rk, SOLVER_POOL[i].rk);
                            if (sim > max_sim) {
                                max_sim = sim;
                                target_idx = i;
                            }
                        }
                    }
                    SOLVER_POOL[target_idx] = s;
                    std::ranges::sort(SOLVER_POOL, [](const auto& a, const auto& b) { return a.ofv < b.ofv; });

                    if (debug && new_best) {
                        std::cout << "\n[DEBUG][pool] Nova melhor solucao pela MH (" << mh 
                                  << "): ofv=" << s.ofv << std::endl;
                    }
                }
            }
            // ====================================================================
            // POLICY 1: NSGA-II (Rank + Crowding Distance)
            // ====================================================================
            else if (updateMethod == 1 && is_mo) {
                std::vector<core::TSol> combined = SOLVER_POOL;
                combined.push_back(s);
                int N_plus_1 = combined.size();

                std::vector<int> rank(N_plus_1, 0);
                std::vector<double> cd(N_plus_1, 0.0);
                std::vector<std::vector<int>> S_dom(N_plus_1); // Soluções dominadas por i
                std::vector<int> n_dom(N_plus_1, 0); // Quantas dominam i
                std::vector<std::vector<int>> fronts(1);

                // Passo 2.1: Identificação de Fronteiras (Fast Non-Dominated Sort)
                for (int p = 0; p < N_plus_1; p++) {
                    for (int q = 0; q < N_plus_1; q++) {
                        if (p == q) continue;
                        
                        bool p_dominates_q = false;
                        bool q_dominates_p = false;
                        bool p_strictly_better = false;
                        bool q_strictly_better = false;

                        for (size_t k = 0; k < s.objs.size(); k++) {
                            if (combined[p].objs[k] < combined[q].objs[k] - 1e-9) p_strictly_better = true;
                            if (combined[q].objs[k] < combined[p].objs[k] - 1e-9) q_strictly_better = true;
                        }

                        if (p_strictly_better && !q_strictly_better) p_dominates_q = true;
                        if (q_strictly_better && !p_strictly_better) q_dominates_p = true;

                        if (p_dominates_q) S_dom[p].push_back(q);
                        else if (q_dominates_p) n_dom[p]++;
                    }

                    if (n_dom[p] == 0) {
                        rank[p] = 1;
                        fronts[0].push_back(p);
                    }
                }

                // Define fronteiras subsequentes
                int i = 0;
                while (!fronts[i].empty()) {
                    std::vector<int> next_front;
                    for (int p : fronts[i]) {
                        for (int q : S_dom[p]) {
                            n_dom[q]--;
                            if (n_dom[q] == 0) {
                                rank[q] = i + 2;
                                next_front.push_back(q);
                            }
                        }
                    }
                    i++;
                    if (!next_front.empty()) fronts.push_back(next_front);
                }

                // Passo 2.2: Cálculo do Crowding Distance
                int num_objs = s.objs.size();
                for (const auto& front : fronts) {
                    if (front.empty()) continue;
                    
                    int l = front.size();
                    for (int idx : front) cd[idx] = 0.0; // Reseta distâncias
                    
                    for (int m = 0; m < num_objs; m++) {
                        // Ordena a fronteira pelo objetivo 'm'
                        std::vector<int> sorted_front = front;
                        std::ranges::sort(sorted_front, [&](int a, int b) {
                            return combined[a].objs[m] < combined[b].objs[m];
                        });

                        // Extremos recebem distância infinita para sempre serem preservados
                        cd[sorted_front[0]] = std::numeric_limits<double>::infinity();
                        cd[sorted_front[l - 1]] = std::numeric_limits<double>::infinity();

                        double obj_min = combined[sorted_front[0]].objs[m];
                        double obj_max = combined[sorted_front[l - 1]].objs[m];
                        double delta = obj_max - obj_min;
                        if (delta < 1e-9) delta = 1.0; // Previne divisão por zero

                        for (int j = 1; j < l - 1; j++) {
                            if (cd[sorted_front[j]] != std::numeric_limits<double>::infinity()) {
                                cd[sorted_front[j]] += (combined[sorted_front[j + 1]].objs[m] - 
                                                        combined[sorted_front[j - 1]].objs[m]) / delta;
                            }
                        }
                    }
                }

                // Passo 2.3: Operador de Comparação (Crowded-Comparison)
                std::vector<int> indices(N_plus_1);
                std::iota(indices.begin(), indices.end(), 0);

                // O melhor é quem tem o Menor Rank. 
                // Em caso de empate no Rank, o melhor é quem tem MAIOR Crowding Distance.
                std::ranges::sort(indices, [&](int a, int b) {
                    if (rank[a] != rank[b]) return rank[a] < rank[b];
                    return cd[a] > cd[b];
                });

                // Passo 2.4: Trunca para o tamanho original e salva de volta no Pool
                for (int k = 0; k < pool_size; k++) {
                    SOLVER_POOL[k] = combined[indices[k]];
                }

                if (debug && rank[N_plus_1 - 1] == 1) { 
                    // Se a nova solução (índice N_plus_1-1 original) entrou na Fronteira 1
                    std::cout << std::format("\nNova solucao Pareto-Otima (T-{} | MH: {})", omp_get_thread_num(), mh);
                }
            }
            // ====================================================================
            // POLICY 2: SPATIAL FRONTIER MEMORY (Niche Geometry)
            // ====================================================================
            else if (updateMethod == 2 && is_mo && s.objs.size() >= 2) {
                
                const int K = 5; 
                int capacity = std::max(1, (pool_size + K - 1) / K); 

                // Passo 1: Encontrar Extremos da Fronteira Atual (E0 e E1)
                int idx_E0 = 0;
                int idx_E1 = 0;
                for (int i = 1; i < pool_size; i++) {
                    if (SOLVER_POOL[i].objs[1] < SOLVER_POOL[idx_E0].objs[1]) idx_E0 = i;
                    if (SOLVER_POOL[i].objs[0] < SOLVER_POOL[idx_E1].objs[0]) idx_E1 = i;
                }

                double E0_z1 = SOLVER_POOL[idx_E0].objs[0];
                double E0_z2 = SOLVER_POOL[idx_E0].objs[1];
                double E1_z1 = SOLVER_POOL[idx_E1].objs[0];
                double E1_z2 = SOLVER_POOL[idx_E1].objs[1];

                double v1 = E1_z1 - E0_z1;
                double v2 = E1_z2 - E0_z2;
                double v_norm_sq = v1 * v1 + v2 * v2;

                // Fallback de colapso: Reta nula (Fronteira com apenas 1 ponto válido)
                if (v_norm_sq < 1e-9) {
                    if (s.ofv < SOLVER_POOL.back().ofv) {
                        SOLVER_POOL.back() = s;
                        std::ranges::sort(SOLVER_POOL, [](const auto& a, const auto& b) { return a.ofv < b.ofv; });
                    }
                } 
                // Normal flow of Spatial Frontier Policy
                else {
                    auto calc_signature = [&](double z1, double z2, double& t, double& d, int& R) {
                        double u1 = z1 - E0_z1;
                        double u2 = z2 - E0_z2;
                        
                        t = (u1 * v1 + u2 * v2) / v_norm_sq;
                        t = std::clamp(t, 0.0, 1.0);
                        
                        double p1 = E0_z1 + t * v1;
                        double p2 = E0_z2 + t * v2;
                        
                        d = std::sqrt((z1 - p1)*(z1 - p1) + (z2 - p2)*(z2 - p2));
                        
                        R = static_cast<int>(t * K);
                        if (R >= K) R = K - 1; 
                    };

                    std::vector<double> pool_t(pool_size);
                    std::vector<double> pool_d(pool_size);
                    std::vector<int> pool_R(pool_size);
                    std::vector<int> count_R(K, 0);

                    for (int i = 0; i < pool_size; i++) {
                        calc_signature(SOLVER_POOL[i].objs[0], SOLVER_POOL[i].objs[1], pool_t[i], pool_d[i], pool_R[i]);
                        count_R[pool_R[i]]++;
                    }

                    double s_t = 0.0;
                    double s_d = 0.0;
                    int s_R;
                    calc_signature(s.objs[0], s.objs[1], s_t, s_d, s_R);

                    bool inserted = false;

                    if (count_R[s_R] >= capacity) {
                        int worst_idx = -1;
                        double max_d = -1.0;
                        for (int i = 0; i < pool_size; i++) {
                            if (pool_R[i] == s_R && pool_d[i] > max_d) {
                                max_d = pool_d[i];
                                worst_idx = i;
                            }
                        }
                        if (worst_idx != -1 && s_d < max_d) {
                            SOLVER_POOL[worst_idx] = s;
                            inserted = true;
                        }
                    } else {
                        int max_count = -1;
                        int crowded_R = -1;
                        for (int r = 0; r < K; r++) {
                            if (r != s_R && count_R[r] > max_count) {
                                max_count = count_R[r];
                                crowded_R = r;
                            }
                        }
                        if (crowded_R != -1) {
                            int worst_idx = -1;
                            double max_d = -1.0;
                            for (int i = 0; i < pool_size; i++) {
                                if (pool_R[i] == crowded_R && pool_d[i] > max_d) {
                                    max_d = pool_d[i];
                                    worst_idx = i;
                                }
                            }
                            if (worst_idx != -1) {
                                SOLVER_POOL[worst_idx] = s;
                                inserted = true;
                            }
                        }
                    }

                    if (inserted) {
                        std::ranges::sort(SOLVER_POOL, [](const auto& a, const auto& b) { return a.ofv < b.ofv; });
                        if (debug && s.ofv < SOLVER_POOL[0].ofv) {
                            std::cout << std::format("\nNovo recorde via Memoria Espacial! (T-{} | MH: {})", omp_get_thread_num(), mh);
                        }
                    }
                } // Fim Else Fluxo Normal
            }
        } // Fim IF (!exists && !is_dominated)
    } // Fim IF (pool_size > 0)
  } // Fim #pragma omp critical(pool_lock) - Tudo sai por aqui com segurança!
}



// -----------------------------------------------------------------------------
// Local Searches & Components
// -----------------------------------------------------------------------------

void ShakeSolution(TSol &s, float betaMin, float betaMax, const int n) {
  int intensity = (int)(n * randomico(betaMin, betaMax)) + 1;
  if (intensity < 1)
    intensity = 1;

  for (int k = 0; k < intensity; k++) {
    int shaking_type = irandomico(1, 4);
    int i = irandomico(0, n - 1);

    if (shaking_type == 1) {
      s.rk[i] = randomico(0, 1);
    } else if (shaking_type == 2) {
      if (s.rk[i] > 0.0001)
        s.rk[i] = 1.0 - s.rk[i];
      else
        s.rk[i] = 0.9999;
    } else if (shaking_type == 3) {
      int j = irandomico(0, n - 1);
      std::swap(s.rk[i], s.rk[j]);
    }

    if (shaking_type == 4 && n > 1) {
      // Swap with neighbor (cuidado com limites)
      int idx = irandomico(0, n - 2);
      std::swap(s.rk[idx], s.rk[idx + 1]);
    }
  }
}

TSol Blending(TSol &s1, TSol &s2, double factor, const int n) {
  TSol s;
  s.rk.resize(n);

  // =================================================================
  // VACINA: Proteção contra vetores vazios (Slots vazios do Pool)
  // Se qualquer uma das soluções de entrada estiver malformada, 
  // nós ignoramos a mistura e geramos chaves aleatórias seguras.
  // =================================================================
  if (s1.rk.size() < static_cast<size_t>(n) || s2.rk.size() < static_cast<size_t>(n)) {
      for (int j = 0; j < n; j++) {
          s.rk[j] = randomico(0, 1);
      }
      return s;
  }

  for (int j = 0; j < n; j++) {
    double value;
    if (randomico(0, 1) < 0.02) { // mutation
      value = randomico(0, 1);
    } else if (randomico(0, 1) < 0.5) {
      value = s1.rk[j];
    } else if (factor == -1) { // Nelder-Mead reflection logic implicitly
      value = std::clamp(1.0 - s2.rk[j], 0.0, 0.9999999);
    } else {
      value = s2.rk[j];
    }
    s.rk[j] = value;
  }
  return s;
}

void NelderMeadSearch(TSol &x1, rkolib::RkoSolver &solver) {
  TSol x2;
  TSol x3;
  int poolSize = 0;

  // =================================================================
  // VACINA 1: LEITURA PROTEGIDA DO POOL
  // =================================================================
  #pragma omp critical(pool_lock)
  {
    poolSize = static_cast<int>(SOLVER_POOL.size());

    // Só sorteia e faz a cópia se o pool for seguro
    if (poolSize >= 2) {
      int k1 = 0;
      int k2 = 0;
      do {
        k1 = irandomico(0, poolSize - 1);
        k2 = irandomico(0, poolSize - 1);
      } while (k1 == k2);

      // Cópia profunda e 100% protegida das soluções do Pool
      x2 = SOLVER_POOL[k1];
      x3 = SOLVER_POOL[k2];
    }
  }

  // Se o pool for pequeno demais, aborta a busca local em segurança
  if (poolSize < 2) return;

  TSol x1Origem = x1;
  TSol xBest = x1;

  bool improved = false;
  bool improvedX1 = false; // Tracks if x1 was improved

  // Helper: Evaluates a candidate solution and updates xBest if necessary
  auto decodeAndUpdate = [&](TSol &candidate) {
    solver.decodeSolution(candidate);
    if (candidate.ofv < xBest.ofv) {
      xBest = candidate;
      improved = true;
      improvedX1 = true;
    }
  };

  auto sortSimplex = [](TSol &a, TSol &b, TSol &c) {
    if (a.ofv > b.ofv)
      std::swap(a, b);
    if (a.ofv > c.ofv)
      std::swap(a, c);
    if (b.ofv > c.ofv)
      std::swap(b, c);
  };



  // Sort x1, x2, x3
  sortSimplex(x1, x2, x3);

  // Centroid
  TSol x0 = Blending(x1, x2, 1, solver.getProblemDimension());
  decodeAndUpdate(x0);

  int iter_count = 1;
  int maxIter = std::max(
      10, static_cast<int>(solver.getProblemDimension() * std::exp(-2)));

  while (iter_count <= maxIter) {
    bool shrink = false;

    // Reflection
    TSol x_r = Blending(x0, x3, -1, solver.getProblemDimension());
    decodeAndUpdate(x_r);

    if (x_r.ofv < x1.ofv) {
      // Expansion
      TSol x_e = Blending(x_r, x0, -1, solver.getProblemDimension());
      decodeAndUpdate(x_e);
      x3 = (x_e.ofv < x_r.ofv) ? x_e : x_r;
    } else if (x_r.ofv < x2.ofv) {
      x3 = x_r;
    } else {
      bool outsite = x_r.ofv < x3.ofv;
      TSol x_c = outsite ? Blending(x_r, x0, 1, solver.getProblemDimension())
                         : Blending(x0, x3, 1, solver.getProblemDimension());
      decodeAndUpdate(x_c);
      if (x_c.ofv < (outsite ? x_r.ofv : x3.ofv)) {
        x3 = x_c;
      } else {
        shrink = true;
      }
    }

    if (shrink) {
      x2 = Blending(x1, x2, 1, solver.getProblemDimension());
      decodeAndUpdate(x2);

      x3 = Blending(x1, x3, 1, solver.getProblemDimension());
      decodeAndUpdate(x3);
    }

    // Sort again
    sortSimplex(x1, x2, x3);

    x0 = Blending(x1, x2, 1, solver.getProblemDimension());
    decodeAndUpdate(x0);

    if (improved) {
      improved = false;
      iter_count = 0;
    } else {
      iter_count++;
    }

    if (SOLVER_SHOULD_STOP)
      return;
  }

  x1 = improvedX1 ? xBest : x1Origem;
}

void runFirstImprovement(rkolib::core::TSol &s, rkolib::core::TSol &sBest,
                         rkolib::RkoSolver &solver,
                         std::span<const int> RKorder, int limitI,
                         int limitJ) {
  for (int i = 0; i < limitI; ++i) {
    for (int j = i + 1; j < limitJ; ++j) {
      std::swap(s.rk[RKorder[i]], s.rk[RKorder[j]]);
      solver.decodeSolution(s);

      if (s.ofv < sBest.ofv) {
        sBest = s;
      } else {
        s = sBest; // Reverte
      }

      if (SOLVER_SHOULD_STOP)
        return;
    }
  }
}

void runBestImprovement(rkolib::core::TSol &s, rkolib::core::TSol &sBest,
                        rkolib::RkoSolver &solver,
                        std::span<const int> RKorder, int limitI, int n) {
  bool improved = false;
  rkolib::core::TSol sCurrent = s;

  for (int i = 0; i < limitI; ++i) {
    for (int j = i + 1; j < n; ++j) {
      std::swap(s.rk[RKorder[i]], s.rk[RKorder[j]]);
      solver.decodeSolution(s);

      if (s.ofv < sBest.ofv) {
        sBest = s;
        improved = true;
      }
      s = sCurrent; // Always revert to test the next neighbot

      if (SOLVER_SHOULD_STOP)
        return;
    }
  }
  if (improved)
    s = sBest;
}

void SwapLS(TSol &s, rkolib::RkoSolver &solver, const int &strategy,
            std::vector<int> &RKorder) {
  std::shuffle(RKorder.begin(), RKorder.end(), SOLVER_RNG);
  rkolib::core::TSol sBest = s;
  const float rate = 1.0f;
  const int n = solver.getProblemDimension();
  const auto limitI = static_cast<int>((n - 1) * rate);
  const auto limitJ = static_cast<int>(n * rate);

  if (strategy == 1) {
    runFirstImprovement(s, sBest, solver, RKorder, limitI, limitJ);
  } else if (strategy == 2) {
    runBestImprovement(s, sBest, solver, RKorder, limitI, n);
  }
}

void InvertLS(TSol &s, rkolib::RkoSolver &solver, const int &strategy,
              std::vector<int> &RKorder) {
  std::shuffle(RKorder.begin(), RKorder.end(), SOLVER_RNG);
  float rate = 1.0;
  int limit = (int)(solver.getProblemDimension() * rate);

  TSol sBest = s;
  TSol sCurrent = s;
  bool improved = false;

  for (int i = 0; i < limit; i++) {
    // invert logic
    if (s.rk[RKorder[i]] > 0.00001)
      s.rk[RKorder[i]] = 1.0 - s.rk[RKorder[i]];
    else
      s.rk[RKorder[i]] = 0.99999;

    solver.decodeSolution(s);

    if (s.ofv < sBest.ofv) {
      sBest = s;
      if (strategy == 1) {
        // s = sBest already true here
      } else {
        improved = true;
      }
    } else {
      if (strategy == 1)
        s = sBest; // Reverts if first impr failed
    }

    if (strategy == 2)
      s = sCurrent; // Always reverts in best impr
    if (SOLVER_SHOULD_STOP)
      return;
  }

  if (strategy == 2 && improved)
    s = sBest;
}

void FareyLS(TSol &s, rkolib::RkoSolver &solver, const int &strategy,
             std::vector<int> &RKorder) {
  std::shuffle(RKorder.begin(), RKorder.end(), SOLVER_RNG);

  static constexpr std::array F = {
      0.00, 0.142857, 0.166667, 0.20,     0.25, 0.285714, 0.333333,
      0.40, 0.428571, 0.50,     0.571429, 0.60, 0.666667, 0.714286,
      0.75, 0.80,     0.833333, 0.857143, 1.0};

  const float rate = 1.0f;
  const auto limit = static_cast<int>(solver.getProblemDimension() * rate);

  TSol sBest = s;
  TSol sCurrent = s;
  bool improved = false;

  for (int i = 0; i < limit; i++) {
    for (size_t j = 0; j < F.size() - 1; j++) {
      s.rk[RKorder[i]] = randomico(F[j], F[j + 1]);
      solver.decodeSolution(s);

      if (s.ofv < sBest.ofv) {
        sBest = s;
        if (strategy == 2)
          improved = true;
      } else {
        if (strategy == 1)
          s = sBest;
      }

      if (strategy == 2)
        s = sCurrent;
      if (SOLVER_SHOULD_STOP)
        return;
    }
  }
  if (strategy == 2 && improved)
    s = sBest;
}

void RVND(TSol &s, rkolib::RkoSolver &solver, const int &strategy,
          std::vector<int> &RKorder) {
  // Define the list of neighborhood structures
  const int numLS = 3;
  enum class LS { SWAP = 1, INVERT, FAREY };

  std::vector<int> NSL(numLS);
  std::iota(NSL.begin(), NSL.end(), 1); // Push with values 1 to numLS

  while (!NSL.empty()) {
    if (SOLVER_SHOULD_STOP)
      return;

    double foCurrent = s.ofv;

    std::uniform_int_distribution dist(size_t{0}, NSL.size() - 1);
    size_t pos = dist(SOLVER_RNG);
    auto k = static_cast<LS>(NSL[pos]);

    using enum LS;
    switch (k) {
    case SWAP:
      SwapLS(s, solver, strategy, RKorder);
      break;
    case INVERT:
      InvertLS(s, solver, strategy, RKorder);
      break;
    case FAREY:
      FareyLS(s, solver, strategy, RKorder);
      break;
    }

    if (s.ofv < foCurrent) {
      NSL.resize(numLS);
      std::iota(NSL.begin(), NSL.end(), 1); // Push with values 1 to numLS
    } else {
      NSL.erase(NSL.begin() + pos);
    }
  }
}

void readParameters(std::string_view method, int control,
                    std::vector<std::vector<double>> &parameters, int numPar) {
#pragma omp critical
  {
    const std::filesystem::path paramFile =
        (control == 0) ? "config/param-offline.txt" : "config/param-online.txt";

    std::ifstream file(paramFile);
    if (!file.is_open()) {
      std::cerr << "Error in open file " << paramFile << ".\n";
      std::exit(1);
    }

    std::string line;
    while (std::getline(file, line)) {
      if (line == method) {
        for (int i = 0; i < numPar; i++) {
          if (std::getline(file, line)) {
            std::string cleaned;
            for (char c : line) {
              if (c != '{' && c != '}' && c != ',' && c != '=' && c != ' ') {
                cleaned += c;
              } else if (!cleaned.empty() && cleaned.back() != ' ') {
                cleaned += ' ';
              }
            }

            std::istringstream iss(cleaned);
            std::string token;
            while (iss >> token) {
              try {
                size_t pos = 0;
                const double aux = std::stod(token, &pos);
                if (pos == token.size()) {
                  parameters[i].emplace_back(aux);
                }
              } catch (const std::invalid_argument &) {
                continue;
              } catch (const std::out_of_range &e) {
                std::cerr << "[Warning][readParameters] Out-of-range token '"
                          << token << "': " << e.what() << "\n";
              }
            }
          }
        }
      }
    }
  }
}

namespace {

[[nodiscard]] YAML::Node
LoadYamlWithFallback(const std::filesystem::path &param_file) {
  if (std::filesystem::exists(param_file)) {
    return YAML::LoadFile(param_file.string());
  }

  const std::string raw = param_file.string();
  const std::filesystem::path alt_file =
      (raw.rfind("../", 0) == 0) ? std::filesystem::path(raw.substr(3))
                                 : (std::filesystem::path("..") / param_file);
  return YAML::LoadFile(alt_file.string());
}

void LoadYamlLogic(const std::filesystem::path &paramFile,
                   std::string_view method, int numPar,
                   std::vector<std::vector<double>> &parameters) {
  try {
    const YAML::Node config = LoadYamlWithFallback(paramFile);
    const std::string method_key(method);

    if (!config[method_key]) {
      std::cerr << "Method '" << method_key << "' not found in " << paramFile
                << std::endl;
      return;
    }

    const YAML::Node &methodNode = config[method_key];

    if (!methodNode.IsSequence()) {
      std::cerr << "Invalid format for method: " << method_key
                << " (expected a list of lists)." << std::endl;
      return;
    }

    const int limit = std::min(numPar, static_cast<int>(methodNode.size()));
    for (int i = 0; i < limit; i++) {
      if (!methodNode[i].IsSequence()) {
        continue;
      }

      for (const auto &val : methodNode[i]) {
        parameters[i].emplace_back(val.as<double>());
      }
    }

  } catch (const YAML::BadFile &) {
    std::cerr << "Error opening YAML file: " << paramFile << std::endl;
    std::exit(1);
  } catch (const YAML::ParserException &e) {
    std::cerr << "Syntax error in YAML: " << e.what() << std::endl;
    std::exit(1);
  } catch (const std::exception &e) {
    std::cerr << "Unknown error: " << e.what() << std::endl;
    std::exit(1);
  }
}

} // namespace

void readParametersYaml(std::string_view method, int control,
                        std::vector<std::vector<double>> &parameters,
                        int numPar) {
  const std::filesystem::path paramFile =
      (control == 0) ? "config/yaml/param-offline.yaml"
                     : "config/yaml/param-online.yaml";

#pragma omp critical
  { LoadYamlLogic(paramFile, method, numPar, parameters); }
}


} // namespace rkolib::core