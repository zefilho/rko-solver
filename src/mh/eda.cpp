#include "rkolib/mh/eda.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <iostream>
#include <limits>
#include <numeric>
#include <ranges>
#include <span>
#include <string_view>
#include <vector>

#include "rkolib/core/method.hpp"
#include "rkolib/core/qlearning.hpp"
#include "rkolib/core/solver.hpp"

namespace rkolib::mh {

using namespace rkolib::core;

namespace {

// Doc v3b Table 4 fixed constants for EDA
static constexpr double kEliteFraction = 0.40;
static constexpr int kMinEliteCount = 3;
static constexpr size_t kMaxEdgesPerKey = 32;
static constexpr double kPruneThreshold = 0.02;
static constexpr int kPoolReadPeriod = 3;
static constexpr int kPoolReadMaxCount = 4;
static constexpr double kPoolTemplateProb = 0.25;

struct WeightedEdge {
  int to = 0;
  double weight = 0.0;
};

struct EdaParams {
  int pop_size = 40;
  double cut = 0.35;
  double alpha = 0.20;
  double eps = 0.10;
};

class SparseEdgeHistogram {
public:
  explicit SparseEdgeHistogram(int dim)
      : n_(dim), adj_(static_cast<size_t>(dim)),
        batch_(static_cast<size_t>(dim)), perm_buf_(static_cast<size_t>(dim)) {
    for (int u = 0; u < n_; ++u) {
      adj_[u].reserve(kMaxEdgesPerKey + 16);
      batch_[u].reserve(64);
    }
  }

  [[nodiscard]] std::span<const WeightedEdge> edges(int u) const noexcept {
    return adj_[u];
  }

  void update(std::span<const TSol> pop, int elite_count,
              std::span<const TSol> pool_sample, double alpha) {
    const int total_train = elite_count + static_cast<int>(pool_sample.size());
    if (total_train <= 0 || n_ < 2) {
      return;
    }

    for (auto &vec : batch_) {
      vec.clear();
    }

    const double w_fwd = 1.0 / static_cast<double>(total_train);
    const double w_rev = 0.5 / static_cast<double>(total_train);

    auto accumulate_solution = [&](const TSol &sol) {
      if (static_cast<int>(sol.rk.size()) < n_) {
        return;
      }
      std::iota(perm_buf_.begin(), perm_buf_.end(), 0);
      std::ranges::sort(perm_buf_, [&sol](int a, int b) {
        return sol.rk[a] < sol.rk[b];
      });

      for (int k = 0; k < n_; ++k) {
        const int u = perm_buf_[k];
        const int v = perm_buf_[(k + 1 == n_) ? 0 : (k + 1)];
        batch_[u].push_back({v, w_fwd});
        batch_[v].push_back({u, w_rev});
      }
    };

    for (int i = 0; i < elite_count; ++i) {
      accumulate_solution(pop[i]);
    }
    for (const auto &sol : pool_sample) {
      accumulate_solution(sol);
    }

    for (int u = 0; u < n_; ++u) {
      auto &b = batch_[u];
      if (!b.empty()) {
        std::ranges::sort(b, [](const WeightedEdge &a, const WeightedEdge &c) {
          return a.to < c.to;
        });
        size_t write = 0;
        for (size_t read = 1; read < b.size(); ++read) {
          if (b[read].to == b[write].to) {
            b[write].weight += b[read].weight;
          } else {
            b[++write] = b[read];
          }
        }
        b.resize(write + 1);
      }

      auto &a = adj_[u];
      if (!initialized_) {
        a.clear();
        for (const auto &edge : b) {
          if (edge.weight >= kPruneThreshold) {
            a.push_back(edge);
          }
        }
      } else {
        const double decay = 1.0 - alpha;
        for (auto &edge : a) {
          edge.weight *= decay;
        }
        for (const auto &edge : b) {
          const double contrib = alpha * edge.weight;
          auto it = std::ranges::find_if(
              a, [&](const WeightedEdge &e) { return e.to == edge.to; });
          if (it != a.end()) {
            it->weight += contrib;
          } else {
            a.push_back({edge.to, contrib});
          }
        }
        std::erase_if(a, [](const WeightedEdge &e) {
          return e.weight < kPruneThreshold;
        });
      }

      if (a.size() > kMaxEdgesPerKey) {
        std::ranges::nth_element(
            a, a.begin() + static_cast<ptrdiff_t>(kMaxEdgesPerKey),
            [](const WeightedEdge &lhs, const WeightedEdge &rhs) {
              return lhs.weight > rhs.weight;
            });
        a.resize(kMaxEdgesPerKey);
      }
    }

    initialized_ = true;
  }

private:
  int n_ = 0;
  bool initialized_ = false;
  std::vector<std::vector<WeightedEdge>> adj_;
  std::vector<std::vector<WeightedEdge>> batch_;
  std::vector<int> perm_buf_;
};

struct EdaSamplingWorkspace {
  std::vector<int> pi;
  std::vector<double> sorted_vals;
  std::vector<int> sigma;
  std::vector<int> unplaced;
  std::vector<int> pos_in_unplaced;

  explicit EdaSamplingWorkspace(int n)
      : pi(static_cast<size_t>(n)), sorted_vals(static_cast<size_t>(n)),
        sigma(static_cast<size_t>(n)), unplaced(static_cast<size_t>(n)),
        pos_in_unplaced(static_cast<size_t>(n)) {}
};

// Algorithm 20: SampleWithTemplate(chi_t, adj, cut, eps) in O(n) total / O(1) per step
void SampleWithTemplate(const TSol &tmpl, const SparseEdgeHistogram &model,
                        double cut, double eps, int n,
                        EdaSamplingWorkspace &ws, TSol &out) {
  out.rk.resize(static_cast<size_t>(n));
  if (n <= 1) {
    if (n == 1 && !tmpl.rk.empty()) {
      out.rk[0] = tmpl.rk[0];
    }
    return;
  }

  std::iota(ws.pi.begin(), ws.pi.end(), 0);
  std::ranges::sort(ws.pi, [&tmpl](int a, int b) {
    return tmpl.rk[a] < tmpl.rk[b];
  });
  for (int k = 0; k < n; ++k) {
    ws.sorted_vals[k] = tmpl.rk[ws.pi[k]];
  }

  const int resampled =
      std::clamp(std::max(2, static_cast<int>(std::lround(cut * n))), 1, n);
  const int keep_len = n - resampled;
  const int start_a = irandomico(0, n - 1);

  std::iota(ws.unplaced.begin(), ws.unplaced.end(), 0);
  std::iota(ws.pos_in_unplaced.begin(), ws.pos_in_unplaced.end(), 0);
  int unplaced_count = n;

  auto remove_unplaced = [&](int key_idx) noexcept {
    const int pos = ws.pos_in_unplaced[key_idx];
    const int last_val = ws.unplaced[unplaced_count - 1];
    ws.unplaced[pos] = last_val;
    ws.pos_in_unplaced[last_val] = pos;
    ws.pos_in_unplaced[key_idx] = -1;
    --unplaced_count;
  };

  for (int k = 0; k < keep_len; ++k) {
    const int key_idx = ws.pi[(start_a + k) % n];
    ws.sigma[k] = key_idx;
    remove_unplaced(key_idx);
  }

  int k_start = keep_len;
  int u = 0;
  if (keep_len > 0) {
    u = ws.sigma[keep_len - 1];
  } else {
    u = ws.unplaced[irandomico(0, unplaced_count - 1)];
    ws.sigma[0] = u;
    remove_unplaced(u);
    k_start = 1;
  }

  std::array<WeightedEdge, kMaxEdgesPerKey> candidates{};
  for (int k = k_start; k < n; ++k) {
    int c_count = 0;
    double w_sum = 0.0;
    for (const auto &edge : model.edges(u)) {
      if (ws.pos_in_unplaced[edge.to] >= 0) {
        candidates[c_count++] = edge;
        w_sum += edge.weight;
      }
    }

    int chosen = -1;
    if (c_count > 0 && randomico(0.0, w_sum + eps) < w_sum) {
      const double r = randomico(0.0, w_sum);
      double acc = 0.0;
      chosen = candidates[c_count - 1].to;
      for (int c = 0; c < c_count; ++c) {
        acc += candidates[c].weight;
        if (r <= acc) {
          chosen = candidates[c].to;
          break;
        }
      }
    } else {
      chosen = ws.unplaced[irandomico(0, unplaced_count - 1)];
    }

    ws.sigma[k] = chosen;
    remove_unplaced(chosen);
    u = chosen;
  }

  // Reuse exact key values of the template aligned to circular start_a
  for (int k = 0; k < n; ++k) {
    out.rk[ws.sigma[k]] = ws.sorted_vals[(start_a + k) % n];
  }
}

void SampleDistinctElitesFromPool(int max_count, std::vector<TSol> &out) {
  out.clear();
  #pragma omp critical(pool_lock)
  {
    const int pool_size = static_cast<int>(SOLVER_POOL.size());
    if (pool_size > 0) {
      const int count = std::min(max_count, pool_size);
      std::vector<int> indices(static_cast<size_t>(pool_size));
      std::iota(indices.begin(), indices.end(), 0);
      std::ranges::shuffle(indices, SOLVER_RNG);
      out.reserve(static_cast<size_t>(count));
      for (int i = 0; i < count; ++i) {
        out.push_back(SOLVER_POOL[indices[i]]);
      }
    }
  }
}

void ResizePopulation(std::vector<TSol> &pop, int target_size, int dim,
                      RkoSolver &solver) {
  const int curr_size = static_cast<int>(pop.size());
  if (target_size == curr_size) {
    return;
  }
  if (target_size < curr_size) {
    pop.resize(static_cast<size_t>(target_size));
    return;
  }
  pop.resize(static_cast<size_t>(target_size));
  for (int i = curr_size; i < target_size; ++i) {
    if (SOLVER_SHOULD_STOP) {
      pop.resize(static_cast<size_t>(i));
      return;
    }
    CreateInitialSolutions(pop[i], dim);
    solver.decodeSolution(pop[i]);
  }
  std::ranges::sort(pop, sortByFitness);
}

} // namespace

// =============================================================================
// MAIN ALGORITHM: EDA (Estimation of Distribution Algorithm - Doc v3b Alg. 19)
// =============================================================================
void EDA(const TRunData &runData, RkoSolver &solver) {
  const char *method = "EDA";
  const int dim = solver.getProblemDimension();

  EdaParams params;
  const double start_time_mh = get_time_in_seconds();
  float current_time = 0.0f;
  double last_nm_time = 0.0;
  const double tau_min_nm_sec = runData.tauMinNM * runData.MAXTIME;
  const double tau_max_nm_sec = runData.tauMaxNM * runData.MAXTIME;

  std::vector<int> rk_order(static_cast<size_t>(dim));
  std::iota(rk_order.begin(), rk_order.end(), 0);

  // ---------------------------------------------------------------------------
  // Q-Learning parameters initialization (4 parameters: p, cut, alpha, eps)
  // ---------------------------------------------------------------------------
  std::vector<TState> S;
  int numPar = 4;
  int numStates = 0;
  double epsilon = 0.95;
  double lf = 0.0;
  double df = 0.8;
  double delta_ql = 0.0;
  const float epsilon_min = 0.1f;
  int st = 0;
  int at = 0;

  std::vector<std::vector<double>> parameters(static_cast<size_t>(numPar));
  readParametersYaml(method, runData.control, parameters, numPar);

  if (runData.control == 0) {
    if (!parameters[0].empty()) params.pop_size = static_cast<int>(parameters[0][0]);
    if (!parameters[1].empty()) params.cut = parameters[1][0];
    if (!parameters[2].empty()) params.alpha = parameters[2][0];
    if (!parameters[3].empty()) params.eps = parameters[3][0];
  } else if (runData.control == 1) {
    CreateStates(parameters, numStates, numPar, S);
    if (runData.qtableLoad == 1) {
      LoadQTable(S, method);
    }
    st = irandomico(0, numStates - 1);
    if (!S.empty()) {
      params.pop_size = static_cast<int>(S[st].par[0]);
      params.cut = S[st].par[1];
      params.alpha = S[st].par[2];
      params.eps = S[st].par[3];
    }
  }

  if (runData.debug > 0) {
    std::cout << "[DEBUG][MH] EDA iniciado. p=" << params.pop_size
              << ", cut=" << params.cut << ", alpha=" << params.alpha
              << ", eps=" << params.eps << std::endl;
  }

  // ---------------------------------------------------------------------------
  // Initial population
  // ---------------------------------------------------------------------------
  std::vector<TSol> pop(static_cast<size_t>(params.pop_size));
  for (int i = 0; i < params.pop_size; ++i) {
    if (SOLVER_SHOULD_STOP) {
      return;
    }
    CreateInitialSolutions(pop[i], dim);
    solver.decodeSolution(pop[i]);
  }
  std::ranges::sort(pop, sortByFitness);

  TSol sBest = pop[0];
  UpdatePoolSolutions(sBest, method, runData.debug, runData.poolUpdateMethod);

  SparseEdgeHistogram model(dim);
  EdaSamplingWorkspace ws(dim);
  std::vector<TSol> pool_sample;
  pool_sample.reserve(static_cast<size_t>(kPoolReadMaxCount));

  int gen = 0;

  // ---------------------------------------------------------------------------
  // Main generational loop
  // ---------------------------------------------------------------------------
  while (current_time < runData.MAXTIME * runData.restart) {
    if (SOLVER_SHOULD_STOP) {
      break;
    }

    ++gen;
    int gen_improv = 0;

    // 1. Online parameter selection (Q-Learning: 1 decision per generation)
    if (runData.control == 1 && !S.empty()) {
      SetQLParameter(epsilon, lf, df, GetEffectiveCycleTime(runData),
                     current_time, static_cast<float>(delta_ql), epsilon_min);
      delta_ql = 0.0;
      at = ChooseAction(S, st, epsilon);
      const int next_st = S[st].Ai[at];
      params.pop_size = static_cast<int>(S[next_st].par[0]);
      params.cut = S[next_st].par[1];
      params.alpha = S[next_st].par[2];
      params.eps = S[next_st].par[3];
    }

    // Adjust population size if p changed online
    ResizePopulation(pop, params.pop_size, dim, solver);
    if (SOLVER_SHOULD_STOP || pop.empty()) {
      break;
    }

    const int pop_n = static_cast<int>(pop.size());
    const int elite_count = std::min(
        pop_n, std::max(kMinEliteCount,
                        static_cast<int>(std::lround(kEliteFraction * pop_n))));

    // 2. Training set: top 40% of EDA + up to 4 pool elites every 3rd generation
    if (gen % kPoolReadPeriod == 1) {
      SampleDistinctElitesFromPool(kPoolReadMaxCount, pool_sample);
    } else {
      pool_sample.clear();
    }

    // 3. Update sparse edge histogram model
    model.update(pop, elite_count, pool_sample, params.alpha);

    // 4. Sample non-elite individuals with template (Algorithm 20)
    int best_sampled_idx = -1;
    double best_sampled_ofv = std::numeric_limits<double>::infinity();

    for (int i = elite_count; i < pop_n; ++i) {
      if (SOLVER_SHOULD_STOP) {
        break;
      }

      const TSol *tmpl = nullptr;
      if (!pool_sample.empty() && randomico(0.0, 1.0) < kPoolTemplateProb) {
        tmpl = &pool_sample[irandomico(0, static_cast<int>(pool_sample.size()) - 1)];
      } else {
        tmpl = &pop[irandomico(0, elite_count - 1)];
      }

      SampleWithTemplate(*tmpl, model, params.cut, params.eps, dim, ws, pop[i]);
      solver.decodeSolution(pop[i]);

      if (pop[i].ofv < best_sampled_ofv) {
        best_sampled_ofv = pop[i].ofv;
        best_sampled_idx = i;
      }
    }

    // 5. Intensify best sampled vector via RVND
    if (best_sampled_idx >= 0 && !SOLVER_SHOULD_STOP) {
      RVND(pop[best_sampled_idx], solver, runData.strategy, rk_order);
    }

    std::ranges::sort(pop, sortByFitness);

    if (pop[0].ofv < sBest.ofv) {
      delta_ql = std::max(delta_ql, ComputeDelta(sBest.ofv, pop[0].ofv));
      sBest = pop[0];
      gen_improv = 1;
      UpdatePoolSolutions(sBest, method, runData.debug, runData.poolUpdateMethod);

      if (runData.debug > 0) {
        std::cout << "[DEBUG][MH] EDA encontrou nova melhor solucao na geracao "
                  << gen << ": ofv=" << sBest.ofv << std::endl;
      }
    }

    // 6. Controlled Nelder-Mead exchange on best individual (Pop[0])
    current_time = static_cast<float>(get_time_in_seconds() - start_time_mh);
    const double dt_nm = current_time - last_nm_time;
    if (!SOLVER_SHOULD_STOP &&
        ((gen_improv == 1 && dt_nm >= tau_min_nm_sec) ||
         (dt_nm >= tau_max_nm_sec))) {
      const double old_ofv = pop[0].ofv;
      NelderMeadSearch(pop[0], solver);
      last_nm_time = get_time_in_seconds() - start_time_mh;

      if (pop[0].ofv < old_ofv) {
        if (pop[0].ofv < sBest.ofv) {
          delta_ql = std::max(delta_ql, ComputeDelta(sBest.ofv, pop[0].ofv));
          sBest = pop[0];
          gen_improv = 1;
          UpdatePoolSolutions(sBest, method, runData.debug,
                              runData.poolUpdateMethod);

          if (runData.debug > 0) {
            std::cout << "[DEBUG][MH] EDA (NM) encontrou nova melhor solucao "
                         "na geracao "
                      << gen << ": ofv=" << sBest.ofv << std::endl;
          }
        }
      }
    }

    // 7. Q-Learning update (binary reward R in {0, 1}; updates st <- S[st].Ai[at])
    if (runData.control == 1 && !S.empty()) {
      const double reward = (gen_improv == 1) ? 1.0 : 0.0;
      UpdateQValue(S, st, at, reward, lf, df);
    }

    current_time = static_cast<float>(get_time_in_seconds() - start_time_mh);
  }

  if (runData.control == 1 && runData.qtableSave == 1 && !S.empty()) {
    SaveQTable(S, st, method);
  }

  if (runData.debug > 0) {
    std::cout << "[DEBUG][MH] EDA finalizado. Geracoes=" << gen
              << ", melhor ofv=" << sBest.ofv << std::endl;
  }
}

} // namespace rkolib::mh
