#include "rkolib/core/method.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <numbers>
#include <numeric>
#include <random>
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

double get_time_in_seconds() {
  return std::chrono::duration<double>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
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
    const int dim = solver.getProblemDimension();
    const int num_perturb = std::max(1, static_cast<int>(std::ceil(0.2 * dim)));
    int clone = 0;
    for (int i = actualSizePool - 1; i > 0; i--) {
      if (std::abs(SOLVER_POOL[i].ofv - SOLVER_POOL[i - 1].ofv) <
          1e-9) { // Safe double comparison
        for (int j = 0; j < num_perturb; j++) {
          int pos = irandomico(0, dim - 1);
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

    ctx.refreshPoolAtomics(static_cast<size_t>(actualSizePool));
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

// Doc v3b Sec. 3.3 & Alg. 3: restrict replacement to bottom half
// {j >= floor(P/2) : ofv[j] > candidate.ofv} using combined score
// 0.5 * rank_term + 0.5 * min_max_rescaled_cosine_similarity.
[[nodiscard]] int SelectBottomHalfReplacementIndex(
    const TSol &candidate, std::span<const TSol> pool) {
  const int pool_size = static_cast<int>(pool.size());
  const int half = pool_size / 2;
  const int bottom_count = pool_size - half;
  const double denom_rank = static_cast<double>(bottom_count);

  static constexpr int kInlineCap = 128;
  std::array<double, kInlineCap> inline_sims{};
  std::vector<double> heap_sims;
  double *sims = inline_sims.data();
  if (bottom_count > kInlineCap) {
    heap_sims.resize(static_cast<size_t>(bottom_count));
    sims = heap_sims.data();
  }

  double min_sim = std::numeric_limits<double>::infinity();
  double max_sim = -std::numeric_limits<double>::infinity();

  for (int idx = half; idx < pool_size; ++idx) {
    if (pool[idx].ofv > candidate.ofv) {
      const double sim = CosineSimilarity(candidate.rk, pool[idx].rk);
      sims[idx - half] = sim;
      min_sim = std::min(min_sim, sim);
      max_sim = std::max(max_sim, sim);
    }
  }

  const double sim_span = max_sim - min_sim;
  int target_idx = pool_size - 1;
  double best_score = -1.0;

  for (int idx = half; idx < pool_size; ++idx) {
    if (pool[idx].ofv <= candidate.ofv) {
      continue;
    }
    const double rank_term = static_cast<double>((idx + 1) - half) / denom_rank;
    const double norm_sim =
        (sim_span > 1e-12) ? ((sims[idx - half] - min_sim) / sim_span) : 0.0;
    const double score = 0.5 * rank_term + 0.5 * norm_sim;
    if (score >= best_score) {
      best_score = score;
      target_idx = idx;
    }
  }
  return target_idx;
}

} // namespace

void UpdatePoolSolutions(core::TSol s, std::string_view mh, const int debug, int updateMethod) {
  const bool is_mo_prefilter = s.objs.size() > 1;
  if (const auto &ctx = SolverContext::instance();
      (!is_mo_prefilter || updateMethod == 0) && ctx.isPoolFull() &&
      s.ofv >= ctx.getWorstPoolOfv()) {
    return;
  }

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
            // POLICY 0: TACTICAL REPLACEMENT (COSINE v3b) OR SINGLE-OBJECTIVE
            // ====================================================================
            if (updateMethod == 0 || !is_mo) {
                if (s.ofv < SOLVER_POOL.back().ofv) {
                    const bool new_best = (s.ofv < SOLVER_POOL[0].ofv);
                    const double inserted_ofv = s.ofv;
                    const int target_idx =
                        SelectBottomHalfReplacementIndex(s, SOLVER_POOL);

                    // Remove SOLVER_POOL[target_idx] and insert s in sorted position in O(P)
                    int pos = target_idx;
                    while (pos > 0 && s.ofv < SOLVER_POOL[pos - 1].ofv) {
                        SOLVER_POOL[pos] = std::move(SOLVER_POOL[pos - 1]);
                        --pos;
                    }
                    SOLVER_POOL[pos] = std::move(s);

                    if (debug && new_best) {
                        std::cout << "\n[DEBUG][pool] Nova melhor solucao pela MH (" << mh
                                  << "): ofv=" << inserted_ofv << std::endl;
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
                while (i < static_cast<int>(fronts.size()) && !fronts[i].empty()) {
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
            SolverContext::instance().refreshPoolAtomics(static_cast<size_t>(pool_size));
        } // Fim IF (!exists && !is_dominated)
    } // Fim IF (pool_size > 0)
  } // Fim #pragma omp critical(pool_lock) - Tudo sai por aqui com segurança!
}



// -----------------------------------------------------------------------------
// Local Searches & Components
// -----------------------------------------------------------------------------

void ShakeSolution(TSol &s, float betaMin, float betaMax, const int n) {
  if (n <= 0) {
    return;
  }

  const double beta = randomico(betaMin, betaMax);
  const int intensity =
      std::clamp(static_cast<int>(std::floor(beta * n)) + 1, 1, n);

  for (int k = 0; k < intensity; ++k) {
    const int shaking_type = irandomico(1, 5);
    const int i = irandomico(0, n - 1);

    if (shaking_type == 1) {
      s.rk[i] = randomico(0, 1);
    } else if (shaking_type == 2) {
      if (s.rk[i] > 0.0001) {
        s.rk[i] = 1.0 - s.rk[i];
      } else {
        s.rk[i] = 0.9999;
      }
    } else if (shaking_type == 3) {
      const int j = irandomico(0, n - 1);
      std::swap(s.rk[i], s.rk[j]);
    } else if (shaking_type == 4 && n > 1) {
      const int idx = irandomico(0, n - 2);
      std::swap(s.rk[idx], s.rk[idx + 1]);
    } else if (shaking_type == 5 && n > 1) {
      std::vector<int> pi(n);
      std::iota(pi.begin(), pi.end(), 0);
      std::ranges::sort(
          pi, [&s](int a, int b) { return s.rk[a] < s.rk[b]; });

      const int maxLen = std::min(n, std::max(2, intensity - k));
      const int len = irandomico(2, maxLen);
      const int start = irandomico(0, n - len);

      for (int left = 0, right = len - 1; left < right; ++left, --right) {
        std::swap(s.rk[pi[start + left]], s.rk[pi[start + right]]);
      }
      k += len - 2;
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

  // Geometric skip for mu = 0.01 + 64-bit bit-packed parent selection (rho = 0.5)
  // Produces the exact same distribution with ~mu*n + n/64 draws instead of 2n (Doc v3b Sec. 4.2)
  auto &rng = SOLVER_RNG;
  static constexpr double kInvLogOneMinusMu = -99.49916247342275; // 1.0 / ln(0.99)
  auto draw_geo_skip = [&rng, n]() noexcept -> int {
    const double u = std::max(1e-16, rng.nextUnit());
    const double raw = std::floor(std::log(u) * kInvLogOneMinusMu);
    return (raw >= static_cast<double>(n)) ? n : static_cast<int>(raw);
  };

  int next_mut = draw_geo_skip();
  uint64_t bits = 0ULL;
  int bits_left = 0;

  for (int j = 0; j < n; ++j) {
    if (j == next_mut) {
      s.rk[j] = rng.nextUnit();
      next_mut = j + 1 + draw_geo_skip();
      continue;
    }
    if (bits_left == 0) {
      bits = rng();
      bits_left = 64;
    }
    const bool take_first = (bits & 1ULL) != 0ULL;
    bits >>= 1;
    --bits_left;

    if (take_first) {
      s.rk[j] = s1.rk[j];
    } else if (factor == -1) { // Nelder-Mead reflection logic
      s.rk[j] = std::clamp(1.0 - s2.rk[j], 0.0, 0.9999999);
    } else {
      s.rk[j] = s2.rk[j];
    }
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

  const int n = solver.getProblemDimension();

  // Centroid (initial best blended point x_bb = x0)
  TSol x0 = Blending(x1, x2, 1, n);
  solver.decodeSolution(x0);
  TSol xBest = x0;

  bool improved = false;
  int iter_count = 0;
  int eval_count = 0;

  // Helper: Evaluates a candidate solution and updates xBest if necessary
  auto decodeAndUpdate = [&](TSol &candidate) {
    solver.decodeSolution(candidate);
    ++eval_count;
    if (candidate.ofv < xBest.ofv) {
      xBest = candidate;
      improved = true;
    }
  };

  while (iter_count <= n && eval_count < n && !SOLVER_SHOULD_STOP) {
    bool shrink = false;

    // Reflection
    TSol x_r = Blending(x0, x3, -1, n);
    decodeAndUpdate(x_r);

    if (x_r.ofv < x1.ofv) {
      // Expansion
      TSol x_e = Blending(x_r, x0, -1, n);
      decodeAndUpdate(x_e);
      x3 = (x_e.ofv < x_r.ofv) ? x_e : x_r;
    } else if (x_r.ofv < x2.ofv) {
      x3 = x_r;
    } else {
      const bool outside = x_r.ofv < x3.ofv;
      TSol x_c = outside ? Blending(x_r, x0, 1, n) : Blending(x0, x3, 1, n);
      decodeAndUpdate(x_c);
      if (x_c.ofv < (outside ? x_r.ofv : x3.ofv)) {
        x3 = x_c;
      } else {
        shrink = true;
      }
    }

    if (shrink) {
      x2 = Blending(x1, x2, 1, n);
      decodeAndUpdate(x2);

      x3 = Blending(x1, x3, 1, n);
      decodeAndUpdate(x3);
    }

    // Sort again
    sortSimplex(x1, x2, x3);

    x0 = Blending(x1, x2, 1, n);
    decodeAndUpdate(x0);

    if (improved) {
      improved = false;
      iter_count = 0;
    } else {
      ++iter_count;
    }
  }

  x1 = (xBest.ofv < x1Origem.ofv) ? xBest : x1Origem;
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
  const int n = solver.getProblemDimension();
  if (n < 2) {
    return;
  }

  rkolib::core::TSol sBest = s;
  const long long totalPairs = static_cast<long long>(n) * (n - 1) / 2;
  const long long maxMoves = 20LL * n;

  if (totalPairs <= maxMoves) {
    std::shuffle(RKorder.begin(), RKorder.end(), SOLVER_RNG);
    const int limitI = n - 1;
    if (strategy == 1) {
      runFirstImprovement(s, sBest, solver, RKorder, limitI, n);
    } else if (strategy == 2) {
      runBestImprovement(s, sBest, solver, RKorder, limitI, n);
    }
    return;
  }

  // Sampled SwapLS: 20 * n random distinct pairs (Doc v3 Algorithm 7 & Table 4)
  rkolib::core::TSol sCurrent = s;
  bool improved = false;
  for (long long m = 0; m < maxMoves; ++m) {
    const int i = irandomico(0, n - 1);
    int j = irandomico(0, n - 2);
    if (j >= i) {
      ++j;
    }

    std::swap(s.rk[i], s.rk[j]);
    solver.decodeSolution(s);

    if (s.ofv < sBest.ofv) {
      sBest = s;
      improved = true;
    } else if (strategy == 1) {
      s = sBest;
    }

    if (strategy == 2) {
      s = sCurrent;
    }

    if (SOLVER_SHOULD_STOP) {
      if (strategy == 2 && improved) {
        s = sBest;
      }
      return;
    }
  }

  if (strategy == 2 && improved) {
    s = sBest;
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

namespace {

struct ChaosConstants {
  // Lorenz attractor + 2nd-order Heun integrator
  static constexpr double kSigma = 10.0;
  static constexpr double kRho = 28.0;
  static constexpr double kBetaLorenz = 8.0 / 3.0;
  static constexpr double kDt = 0.01;
  static constexpr double kC0 = 6.0 * std::numbers::sqrt2; // ~8.48528
  static constexpr double kLorenzScale = 12.0;
  static constexpr int kBurnInLorenz = 500;
  static constexpr int kStepsPerMove = 20;

  // Kent map & golden-ratio ergodic guard
  static constexpr double kKentA = 0.4;
  static constexpr int kBurnInKent = 50;
  static constexpr double kGoldenInv = 0.6180339887498949; // (sqrt(5) - 1) / 2
  static constexpr double kTwoOverPi = 2.0 / std::numbers::pi;

  // Radius thermodynamics, attraction to sBest, and Cauchy sparse escape
  static constexpr double kRadiusInit = 0.45;
  static constexpr double kRadiusMin = 0.05;
  static constexpr double kRadiusMaxUp0 = 1.00;
  static constexpr double kContract = 0.85;
  static constexpr double kExpand = 1.50;
  static constexpr double kAlpha = 0.25;
  static constexpr double kCauchyScale = 0.15;
};

[[nodiscard]] inline double StepKentMap(double u) noexcept {
  if (u <= 0.0 || u >= 1.0) {
    u = std::numbers::inv_pi; // ~0.31831
  }
  return (u <= ChaosConstants::kKentA)
             ? (u / ChaosConstants::kKentA)
             : ((1.0 - u) / (1.0 - ChaosConstants::kKentA));
}

struct LorenzAttractor {
  double x = 1.0;
  double y = 1.0;
  double z = 1.0;

  inline void stepHeun() noexcept {
    using C = ChaosConstants;
    const double dx1 = C::kSigma * (y - x);
    const double dy1 = x * (C::kRho - z) - y;
    const double dz1 = x * y - C::kBetaLorenz * z;
    const double x1 = x + C::kDt * dx1;
    const double y1 = y + C::kDt * dy1;
    const double z1 = z + C::kDt * dz1;
    const double dx2 = C::kSigma * (y1 - x1);
    const double dy2 = x1 * (C::kRho - z1) - y1;
    const double dz2 = x1 * y1 - C::kBetaLorenz * z1;
    x += 0.5 * C::kDt * (dx1 + dx2);
    y += 0.5 * C::kDt * (dy1 + dy2);
    z += 0.5 * C::kDt * (dz1 + dz2);
  }
};

} // namespace

void ChaosLS(TSol &s, rkolib::RkoSolver &solver, const int &strategy) {
  using C = ChaosConstants;
  const int n = solver.getProblemDimension();
  if (n <= 0 || s.rk.size() < static_cast<size_t>(n)) {
    return;
  }

  // [1] Ergodic initialization folding all keys of s.rk + 50-step Kent burn-in
  double k_state = s.rk[0];
  for (int i = 1; i < n; ++i) {
    k_state = std::fmod(StepKentMap(k_state) + s.rk[i] * C::kGoldenInv, 1.0);
  }
  for (int b = 0; b < C::kBurnInKent; ++b) {
    k_state = StepKentMap(k_state);
  }

  LorenzAttractor lorenz{1.0 + 0.1 * k_state, 1.0 + 0.1 * k_state,
                         1.0 + 0.1 * k_state};
  double x_log = StepKentMap(k_state);

  for (int b = 0; b < C::kBurnInLorenz; ++b) {
    lorenz.stepHeun();
  }

  // Thread-local deterministic xoshiro256++ (32B on stack) for Cauchy escape
  const uint64_t seed =
      static_cast<uint64_t>(k_state * 1e12) ^
      (static_cast<uint64_t>(n) * 0x9e3779b97f4a7c15ULL);
  Xoshiro256pp rng(seed);
  std::cauchy_distribution<double> cauchy_dist(0.0, C::kCauchyScale);

  TSol sBest = s;
  TSol sCur = s;
  std::vector<double> cur_objs = sCur.objs;

  double radius = C::kRadiusInit;
  int fails = 0;
  const int max_moves = 18 * n;
  const int max_fails = 4 * n;
  const int escape_keys = std::min(2, n);

  for (int move = 0; move < max_moves; ++move) {
    if (SOLVER_SHOULD_STOP) {
      break;
    }

    // [4] Quadratic decreasing inertia and adaptive upper radius bound
    const double p =
        static_cast<double>(move) / static_cast<double>(max_moves);
    const double omega = 1.0 - p * p;
    const double radius_max_up =
        std::max(C::kRadiusMin, C::kRadiusMaxUp0 * omega);

    // [6] Sparse Cauchy escape (k <= 2) under stagnation (First-Improvement)
    if (strategy == 1 && fails > max_fails) {
      sCur = sBest;
      for (int l = 0; l < escape_keys; ++l) {
        const int q = rng.nextInt(0, n - 1);
        const double eta = cauchy_dist(rng);
        sCur.rk[q] = ReflectKey(sCur.rk[q] + eta);
      }
      solver.decodeSolution(sCur);
      cur_objs.assign(sCur.objs.begin(), sCur.objs.end());
      if (sCur.ofv < sBest.ofv) {
        sBest = sCur;
      }
      fails = 0;
      radius = C::kRadiusInit;
      continue;
    }

    // Advance Lorenz attractor (20 Heun steps)
    for (int step = 0; step < C::kStepsPerMove; ++step) {
      lorenz.stepHeun();
    }

    // [2] Logistic map with continuous ergodic guard (Kent + golden rotation)
    x_log = 4.0 * x_log * (1.0 - x_log);
    if (x_log < 1e-5 || x_log > 0.99999 || std::abs(x_log - 0.5) < 1e-7 ||
        std::abs(x_log - 0.75) < 1e-7) {
      k_state = std::fmod(StepKentMap(k_state) + C::kGoldenInv, 1.0);
      x_log = k_state;
    }

    // Uniform coordinate selection via arcsine transform
    const double u = C::kTwoOverPi * std::asin(std::sqrt(x_log));
    const int idx = std::min(n - 1, static_cast<int>(std::floor(u * n)));

    // [3] Calibrated chaotic displacement (S_L = 12.0)
    const double sgn = (lorenz.x >= 0.0) ? 1.0 : -1.0;
    const double d =
        std::clamp((lorenz.x - sgn * C::kC0) / C::kLorenzScale, -1.0, 1.0);
    const double delta = radius * d;

    if (strategy == 1) {
      // [5] Hybrid perturbation: chaotic step + decaying attraction to sBest
      const double old_key = sCur.rk[idx];
      const double old_ofv = sCur.ofv;
      const double attraction = C::kAlpha * omega * (sBest.rk[idx] - old_key);

      sCur.rk[idx] = ReflectKey(old_key + delta + attraction);
      solver.decodeSolution(sCur);

      if (sCur.ofv < old_ofv) {
        cur_objs.assign(sCur.objs.begin(), sCur.objs.end());
        if (sCur.ofv < sBest.ofv) {
          sBest = sCur;
          radius = std::max(C::kRadiusMin, C::kContract * radius);
          fails = 0;
        }
      } else {
        sCur.rk[idx] = old_key;
        sCur.ofv = old_ofv;
        sCur.objs.assign(cur_objs.begin(), cur_objs.end());
        ++fails;
        if (fails % n == 0) {
          radius = std::min(radius_max_up, C::kExpand * radius);
        }
      }
    } else {
      // Best-Improvement: O(1) single-key rollback around original input s
      const double orig_key = s.rk[idx];
      const double attraction = C::kAlpha * omega * (sBest.rk[idx] - orig_key);
      s.rk[idx] = ReflectKey(orig_key + delta + attraction);
      solver.decodeSolution(s);

      if (s.ofv < sBest.ofv) {
        sBest = s;
        radius = std::max(C::kRadiusMin, C::kContract * radius);
        fails = 0;
      } else {
        ++fails;
        if (fails % n == 0) {
          radius = std::min(radius_max_up, C::kExpand * radius);
        }
      }
      s.rk[idx] = orig_key;
    }
  }

  s = std::move(sBest);
}

void RVND(TSol &s, rkolib::RkoSolver &solver, const int &strategy,
          std::vector<int> &RKorder) {
  // Define the list of neighborhood structures (Doc v3 Algorithm 6 & Table 4)
  static constexpr int kNumLS = 4;
  static constexpr int kMaxExplorations = 5 * kNumLS; // 20
  enum class LS { SWAP = 1, INVERT, FAREY, CHAOS };

  std::vector<int> NSL(kNumLS);
  std::iota(NSL.begin(), NSL.end(), 1); // Push with values 1 to kNumLS

  int it = 0;
  while (!NSL.empty() && it < kMaxExplorations && !SOLVER_SHOULD_STOP) {
    ++it;
    const double foCurrent = s.ofv;

    std::uniform_int_distribution dist(size_t{0}, NSL.size() - 1);
    const size_t pos = dist(SOLVER_RNG);
    const auto k = static_cast<LS>(NSL[pos]);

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
    case CHAOS:
      ChaosLS(s, solver, strategy);
      break;
    }

    if (s.ofv < foCurrent) {
      NSL.resize(kNumLS);
      std::iota(NSL.begin(), NSL.end(), 1);
    } else {
      NSL.erase(NSL.begin() + static_cast<std::ptrdiff_t>(pos));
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