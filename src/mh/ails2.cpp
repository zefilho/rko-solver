#include "rkolib/mh/ails2.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <iostream>
#include <limits>
#include <numeric>
#include <optional>
#include <ranges>
#include <string_view>
#include <vector>

#include "rkolib/core/method.hpp"
#include "rkolib/core/qlearning.hpp"
#include "rkolib/core/solver.hpp"

namespace rkolib::mh {

using namespace rkolib::core;

namespace {

// Doc v3b Table 4 fixed constants for AILS-II
static constexpr int kNumOperators = 3;
static constexpr std::array<double, kNumOperators> kInitialOmega = {0.10, 0.08,
                                                                    0.10};
static constexpr double kMinOmega = 0.01;
static constexpr double kMaxOmega = 0.50;
static constexpr double kMinScaleFactor = 0.67;
static constexpr double kMaxScaleFactor = 1.50;
static constexpr int kMaxNoImpWindows = 5;

struct Ails2Params {
  double d_beta = 0.15;
  double eta = 0.15;
  int gamma = 15;
};

struct Ails2OperatorTracker {
  std::array<double, kNumOperators> omega = kInitialOmega;
  std::array<double, kNumOperators> dist_sum{};
  std::array<int, kNumOperators> uses{};

  void recordAndAdapt(int op, double dist, double d_beta, int gamma) noexcept {
    dist_sum[op] += dist;
    uses[op] += 1;
    if (uses[op] >= gamma) {
      const double avg_d = dist_sum[op] / static_cast<double>(uses[op]);
      const double factor = std::clamp(
          0.5 + 0.5 * (d_beta / std::max(avg_d, 0.01)), kMinScaleFactor,
          kMaxScaleFactor);
      omega[op] = std::clamp(omega[op] * factor, kMinOmega, kMaxOmega);
      dist_sum[op] = 0.0;
      uses[op] = 0;
    }
  }
};

struct Ails2Workspace {
  std::vector<int> order_ref;
  std::vector<int> order_cand;
  std::vector<int> pos_cand;
  std::vector<int> scatter_indices;
  std::vector<double> block_vals;

  explicit Ails2Workspace(int n)
      : order_ref(static_cast<size_t>(n)), order_cand(static_cast<size_t>(n)),
        pos_cand(static_cast<size_t>(n)),
        scatter_indices(static_cast<size_t>(n)),
        block_vals(static_cast<size_t>(n)) {
    std::iota(scatter_indices.begin(), scatter_indices.end(), 0);
  }
};

// Apply operator h in {0: Block, 1: Scatter, 2: Swaps} with intensity omega_h
void ApplyPerturbation(const TSol &sRef, int op, double omega_h, int n,
                       Ails2Workspace &ws, TSol &sCand) {
  sCand = sRef;
  if (n <= 1) {
    if (n == 1) {
      sCand.rk[0] = randomico(0.0, 1.0);
    }
    return;
  }

  const int k =
      std::min(n, std::max(2, static_cast<int>(std::lround(omega_h * n))));

  if (op == 0) {
    // Operator 0 — Block on sorted key order
    std::iota(ws.order_ref.begin(), ws.order_ref.end(), 0);
    std::ranges::sort(ws.order_ref, [&sRef](int a, int b) {
      return sRef.rk[a] < sRef.rk[b];
    });

    const int start_a = irandomico(0, n - 1);
    if (randomico(0.0, 1.0) < 0.5) {
      // 50%: assign new random keys to the k block positions
      for (int t = 0; t < k; ++t) {
        const int idx = ws.order_ref[(start_a + t) % n];
        sCand.rk[idx] = randomico(0.0, 1.0);
      }
    } else {
      // 50%: reverse (25%) or shuffle (25%) the key values of the block
      for (int t = 0; t < k; ++t) {
        const int idx = ws.order_ref[(start_a + t) % n];
        ws.block_vals[t] = sCand.rk[idx];
      }
      if (randomico(0.0, 1.0) < 0.5) {
        for (int t = 0; t < k; ++t) {
          const int idx = ws.order_ref[(start_a + t) % n];
          sCand.rk[idx] = ws.block_vals[k - 1 - t];
        }
      } else {
        std::shuffle(ws.block_vals.begin(), ws.block_vals.begin() + k,
                     SOLVER_RNG);
        for (int t = 0; t < k; ++t) {
          const int idx = ws.order_ref[(start_a + t) % n];
          sCand.rk[idx] = ws.block_vals[t];
        }
      }
    }
  } else if (op == 1) {
    // Operator 1 — Scatter: k distinct random keys reset to U(0, 1)
    for (int t = 0; t < k; ++t) {
      const int j = irandomico(t, n - 1);
      std::swap(ws.scatter_indices[t], ws.scatter_indices[j]);
      sCand.rk[ws.scatter_indices[t]] = randomico(0.0, 1.0);
    }
  } else {
    // Operator 2 — Swaps: k exchanges of two distinct random keys
    for (int t = 0; t < k; ++t) {
      const int i = irandomico(0, n - 1);
      int j = irandomico(0, n - 2);
      if (j >= i) {
        ++j;
      }
      std::swap(sCand.rk[i], sCand.rk[j]);
    }
  }
}

// Normalized broken-adjacency distance in O(n log n) (Doc v3b Sec. 6.11)
[[nodiscard]] double ComputeBrokenAdjacencyDistance(const TSol &sRef,
                                                    const TSol &sCand, int n,
                                                    Ails2Workspace &ws) {
  if (n <= 1) {
    return 0.0;
  }

  std::iota(ws.order_ref.begin(), ws.order_ref.end(), 0);
  std::ranges::sort(ws.order_ref, [&sRef](int a, int b) {
    return sRef.rk[a] < sRef.rk[b];
  });

  std::iota(ws.order_cand.begin(), ws.order_cand.end(), 0);
  std::ranges::sort(ws.order_cand, [&sCand](int a, int b) {
    return sCand.rk[a] < sCand.rk[b];
  });

  for (int r = 0; r < n; ++r) {
    ws.pos_cand[ws.order_cand[r]] = r;
  }

  int broken = 0;
  for (int i = 0; i < n - 1; ++i) {
    const int p1 = ws.pos_cand[ws.order_ref[i]];
    const int p2 = ws.pos_cand[ws.order_ref[i + 1]];
    if (std::abs(p1 - p2) != 1) {
      ++broken;
    }
  }
  return static_cast<double>(broken) / static_cast<double>(n - 1);
}

[[nodiscard]] std::optional<TSol> SampleRandomEliteFromPool() {
  std::optional<TSol> elite;
  #pragma omp critical(pool_lock)
  {
    if (!SOLVER_POOL.empty()) {
      const int idx = irandomico(0, static_cast<int>(SOLVER_POOL.size()) - 1);
      elite = SOLVER_POOL[idx];
    }
  }
  return elite;
}

} // namespace

// =============================================================================
// MAIN ALGORITHM: AILS-II (Adaptive Iterated Local Search II - Doc v3b Alg. 24)
// =============================================================================
void AILS2(const TRunData &runData, RkoSolver &solver) {
  const char *method = "AILS-II";
  const int dim = solver.getProblemDimension();

  Ails2Params params;
  const double start_time_mh = get_time_in_seconds();
  float current_time = 0.0f;
  double last_nm_time = 0.0;
  const double tau_min_nm_sec = runData.tauMinNM * runData.MAXTIME;
  const double tau_max_nm_sec = runData.tauMaxNM * runData.MAXTIME;

  std::vector<int> rk_order(static_cast<size_t>(dim));
  std::iota(rk_order.begin(), rk_order.end(), 0);

  // ---------------------------------------------------------------------------
  // Q-Learning parameters initialization (3 parameters: d_beta, eta, gamma)
  // ---------------------------------------------------------------------------
  std::vector<TState> S;
  int numPar = 3;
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
    if (!parameters[0].empty()) params.d_beta = parameters[0][0];
    if (!parameters[1].empty()) params.eta = parameters[1][0];
    if (!parameters[2].empty()) params.gamma = static_cast<int>(parameters[2][0]);
  } else if (runData.control == 1) {
    CreateStates(parameters, numStates, numPar, S);
    if (runData.qtableLoad == 1) {
      LoadQTable(S, method);
    }
    st = irandomico(0, numStates - 1);
    if (!S.empty()) {
      params.d_beta = S[st].par[0];
      params.eta = S[st].par[1];
      params.gamma = static_cast<int>(S[st].par[2]);
    }
  }

  if (runData.debug > 0) {
    std::cout << "[DEBUG][MH] AILS-II iniciado. dBeta=" << params.d_beta
              << ", eta=" << params.eta << ", gamma=" << params.gamma
              << std::endl;
  }

  // ---------------------------------------------------------------------------
  // Initialization (Algorithm 24, lines 1-2)
  // ---------------------------------------------------------------------------
  TSol sBest;
  CreateInitialSolutions(sBest, dim);
  solver.decodeSolution(sBest);
  if (!SOLVER_SHOULD_STOP) {
    RVND(sBest, solver, runData.strategy, rk_order);
  }
  UpdatePoolSolutions(sBest, method, runData.debug, runData.poolUpdateMethod);

  TSol sRef = sBest;
  TSol sCand;
  Ails2OperatorTracker tracker;
  Ails2Workspace ws(dim);

  double f_bar = sBest.ofv;
  int no_imp_windows = 0;
  int window_count = 0;
  bool first_window = true;

  // ---------------------------------------------------------------------------
  // Main window loop (Algorithm 24, lines 3-16)
  // ---------------------------------------------------------------------------
  while (current_time < runData.MAXTIME * runData.restart) {
    if (SOLVER_SHOULD_STOP) {
      break;
    }

    ++window_count;
    int window_improv = 0;

    // 1. Q-Learning decision (one decision per window of gamma iterations)
    if (runData.control == 1 && !S.empty()) {
      SetQLParameter(epsilon, lf, df, GetEffectiveCycleTime(runData),
                     current_time, static_cast<float>(delta_ql), epsilon_min);
      delta_ql = 0.0;

      if (first_window) {
        // Keep initial state for the first full window evaluation
        at = 0;
        for (size_t a = 0; a < S[st].Ai.size(); ++a) {
          if (S[st].Ai[a] == st) {
            at = static_cast<int>(a);
            break;
          }
        }
        first_window = false;
      } else {
        at = ChooseAction(S, st, epsilon);
      }

      const int next_st = S[st].Ai[at];
      params.d_beta = S[next_st].par[0];
      params.eta = S[next_st].par[1];
      params.gamma = std::max(1, static_cast<int>(S[next_st].par[2]));
    }

    double window_ofv_sum = 0.0;
    int done_iters = 0;

    // 2. Execute window of gamma iterations
    for (int it = 0; it < params.gamma; ++it) {
      if (SOLVER_SHOULD_STOP) {
        break;
      }

      const int h = irandomico(0, kNumOperators - 1);
      ApplyPerturbation(sRef, h, tracker.omega[h], dim, ws, sCand);
      solver.decodeSolution(sCand);

      if (!SOLVER_SHOULD_STOP) {
        RVND(sCand, solver, runData.strategy, rk_order);
      }

      const double dist = ComputeBrokenAdjacencyDistance(sRef, sCand, dim, ws);
      tracker.recordAndAdapt(h, dist, params.d_beta, params.gamma);

      window_ofv_sum += sCand.ofv;
      ++done_iters;

      int iter_improv = 0;
      if (sCand.ofv < sBest.ofv) {
        delta_ql = std::max(delta_ql, ComputeDelta(sBest.ofv, sCand.ofv));
        sBest = sCand;
        window_improv = 1;
        iter_improv = 1;
        UpdatePoolSolutions(sBest, method, runData.debug,
                            runData.poolUpdateMethod);

        if (runData.debug > 0) {
          std::cout
              << "[DEBUG][MH] AILS-II encontrou nova melhor solucao na janela "
              << window_count << ": ofv=" << sBest.ofv << std::endl;
        }
      }

      // Adaptive acceptance criterion (Algorithm 24, line 10)
      const double threshold =
          sBest.ofv + params.eta * std::max(0.0, f_bar - sBest.ofv);
      if (sCand.ofv <= threshold) {
        sRef = sCand;
      }

      // Controlled Nelder-Mead exchange on reference solution (line 11)
      current_time = static_cast<float>(get_time_in_seconds() - start_time_mh);
      const double dt_nm = current_time - last_nm_time;
      if (!SOLVER_SHOULD_STOP &&
          ((iter_improv == 1 && dt_nm >= tau_min_nm_sec) ||
           (dt_nm >= tau_max_nm_sec))) {
        const double old_ref_ofv = sRef.ofv;
        NelderMeadSearch(sRef, solver);
        last_nm_time = get_time_in_seconds() - start_time_mh;

        if (sRef.ofv < old_ref_ofv && sRef.ofv < sBest.ofv) {
          delta_ql = std::max(delta_ql, ComputeDelta(sBest.ofv, sRef.ofv));
          sBest = sRef;
          window_improv = 1;
          UpdatePoolSolutions(sBest, method, runData.debug,
                              runData.poolUpdateMethod);

          if (runData.debug > 0) {
            std::cout << "[DEBUG][MH] AILS-II (NM) encontrou nova melhor "
                         "solucao na janela "
                      << window_count << ": ofv=" << sBest.ofv << std::endl;
          }
        }
      }
    }

    // 3. Update moving average of local optima cost (line 12)
    if (done_iters > 0) {
      const double window_mean =
          window_ofv_sum / static_cast<double>(done_iters);
      f_bar = 0.5 * f_bar + 0.5 * window_mean;
    }

    // 4. Q-Learning update (binary reward R in {0, 1}; updates st <- S[st].Ai[at])
    if (runData.control == 1 && !S.empty()) {
      const double reward = (window_improv == 1) ? 1.0 : 0.0;
      UpdateQValue(S, st, at, reward, lf, df);
    }

    // 5. Pool restart after 5 non-improving windows (lines 14-16)
    if (window_improv == 1) {
      no_imp_windows = 0;
    } else {
      ++no_imp_windows;
      if (no_imp_windows >= kMaxNoImpWindows) {
        if (auto elite = SampleRandomEliteFromPool(); elite.has_value()) {
          sRef = std::move(*elite);
        } else {
          sRef = sBest;
          ShakeSolution(sRef, 0.20f, 0.30f, dim);
          solver.decodeSolution(sRef);
        }
        no_imp_windows = 0;
      }
    }

    current_time = static_cast<float>(get_time_in_seconds() - start_time_mh);
  }

  if (runData.control == 1 && runData.qtableSave == 1 && !S.empty()) {
    SaveQTable(S, st, method);
  }

  if (runData.debug > 0) {
    std::cout << "[DEBUG][MH] AILS-II finalizado. Janelas=" << window_count
              << ", melhor ofv=" << sBest.ofv << std::endl;
  }
}

} // namespace rkolib::mh
