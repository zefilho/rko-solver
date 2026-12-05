#include "rkolib/mh/alns.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <iostream>
#include <limits>
#include <numeric>
#include <optional>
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

static constexpr int kNumDestroy = 4;
static constexpr int kNumRepair = 3;
static constexpr int kSegmentLength = 50;
static constexpr int kGreedyFareySamples = 6;
static constexpr double kReactionFactor = 0.1;
static constexpr double kMinWeight = 0.05;
static constexpr double kScoreBest = 33.0;
static constexpr double kScoreBetter = 9.0;
static constexpr double kScoreAccepted = 13.0;
static constexpr double kFinalTemp = 0.01;
static constexpr double kReannealFactor = 0.3;

static constexpr std::array<double, 19> kFarey7 = {
    0.0,       1.0 / 7.0, 1.0 / 6.0, 1.0 / 5.0, 1.0 / 4.0,
    2.0 / 7.0, 1.0 / 3.0, 2.0 / 5.0, 3.0 / 7.0, 0.5,
    4.0 / 7.0, 3.0 / 5.0, 2.0 / 3.0, 5.0 / 7.0, 0.75,
    4.0 / 5.0, 5.0 / 6.0, 6.0 / 7.0, 0.9999999};

template <size_t N>
struct AdaptiveOperatorSet {
  std::array<double, N> weights{};
  std::array<double, N> scores{};
  std::array<int, N> uses{};

  AdaptiveOperatorSet() { weights.fill(1.0); }

  [[nodiscard]] int selectRoulette() const {
    double total = 0.0;
    for (const double w : weights) {
      total += w;
    }
    if (total <= 0.0) {
      return irandomico(0, static_cast<int>(N) - 1);
    }

    const double r = randomico(0.0, total);
    double acc = 0.0;
    for (size_t i = 0; i < N; ++i) {
      acc += weights[i];
      if (r <= acc) {
        return static_cast<int>(i);
      }
    }
    return static_cast<int>(N) - 1;
  }

  void recordStep(int op, double score) {
    if (op >= 0 && static_cast<size_t>(op) < N) {
      scores[op] += score;
      uses[op] += 1;
    }
  }

  void updateWeights() {
    for (size_t i = 0; i < N; ++i) {
      if (uses[i] > 0) {
        const double avg_score = scores[i] / static_cast<double>(uses[i]);
        weights[i] = std::max(
            kMinWeight, (1.0 - kReactionFactor) * weights[i] +
                            kReactionFactor * avg_score);
      }
      scores[i] = 0.0;
      uses[i] = 0;
    }
  }
};

struct AlnsParams {
  float beta_min = 0.10f;
  float beta_max = 0.30f;
  double t0 = 0.5;
  double alpha = 0.95;
};

struct AlnsState {
  double avg_delta = 0.0;
  int step_count = 0;
  double start_time_mh = 0.0;
  double last_nm_time = 0.0;
  double tau_min_nm_sec = 0.0;
  double tau_max_nm_sec = 0.0;
  double delta_ql = 0.0;
  float current_time = 0.0f;
  std::vector<int> rk_order;
  AdaptiveOperatorSet<kNumDestroy> destroy_ops;
  AdaptiveOperatorSet<kNumRepair> repair_ops;
  std::string_view method = "ALNS";
};

[[nodiscard]] std::optional<TSol> SampleRandomEliteFromPool() {
  std::optional<TSol> elite;
#pragma omp critical(pool_lock)
  {
    if (!SOLVER_POOL.empty()) {
      const auto idx =
          irandomico(0, static_cast<int>(SOLVER_POOL.size()) - 1);
      elite = SOLVER_POOL[idx];
    }
  }
  return elite;
}

[[nodiscard]] int FindKeepActionIndex(const std::vector<TState> &S, int st) {
  if (st < 0 || st >= static_cast<int>(S.size())) {
    return 0;
  }
  for (size_t a = 0; a < S[st].Ai.size(); ++a) {
    if (S[st].Ai[a] == st) {
      return static_cast<int>(a);
    }
  }
  return 0;
}

// -------------------------------------------------------------------------
// Destroy Operators (0: Random, 1: Related, 2: Segment, 3: Pool)
// -------------------------------------------------------------------------
[[nodiscard]] std::vector<int> DestroyKeys(const TSol &s, int op, int k,
                                           int dim) {
  k = std::clamp(k, 1, dim);
  std::vector<int> removed;
  removed.reserve(k);

  if (op == 0) {
    // Random: K distinct random indices
    std::vector<int> indices(dim);
    std::iota(indices.begin(), indices.end(), 0);
    std::ranges::shuffle(indices, SOLVER_RNG);
    removed.assign(indices.begin(), indices.begin() + k);
    return removed;
  }

  if (op == 1) {
    // Related: seed key r + K-1 keys closest in value |rk[j] - rk[r]|
    const int seed_idx = irandomico(0, dim - 1);
    const double seed_val = s.rk[seed_idx];
    std::vector<int> indices(dim);
    std::iota(indices.begin(), indices.end(), 0);
    std::ranges::nth_element(
        indices, indices.begin() + (k - 1),
        [&](int a, int b) {
          if (a == seed_idx) {
            return true;
          }
          if (b == seed_idx) {
            return false;
          }
          return std::abs(s.rk[a] - seed_val) < std::abs(s.rk[b] - seed_val);
        });
    removed.assign(indices.begin(), indices.begin() + k);
    return removed;
  }

  if (op == 2) {
    // Segment: K consecutive cyclic keys starting at a
    const int start = irandomico(0, dim - 1);
    for (int t = 0; t < k; ++t) {
      removed.push_back((start + t) % dim);
    }
    return removed;
  }

  // Pool: K random keys among those differing from a random elite solution
  std::vector<int> diff_indices;
  std::vector<int> same_indices;
  if (const auto elite = SampleRandomEliteFromPool();
      elite.has_value() && elite->rk.size() >= static_cast<size_t>(dim)) {
    diff_indices.reserve(dim);
    same_indices.reserve(dim);
    for (int j = 0; j < dim; ++j) {
      if (std::abs(s.rk[j] - elite->rk[j]) > 1e-9) {
        diff_indices.push_back(j);
      } else {
        same_indices.push_back(j);
      }
    }
    std::ranges::shuffle(diff_indices, SOLVER_RNG);
    const int take_diff = std::min(k, static_cast<int>(diff_indices.size()));
    removed.insert(removed.end(), diff_indices.begin(),
                   diff_indices.begin() + take_diff);
    if (take_diff < k) {
      std::ranges::shuffle(same_indices, SOLVER_RNG);
      const int rem =
          std::min(k - take_diff, static_cast<int>(same_indices.size()));
      removed.insert(removed.end(), same_indices.begin(),
                     same_indices.begin() + rem);
    }
    return removed;
  }

  // Fallback if pool is empty
  std::vector<int> indices(dim);
  std::iota(indices.begin(), indices.end(), 0);
  std::ranges::shuffle(indices, SOLVER_RNG);
  removed.assign(indices.begin(), indices.begin() + k);
  return removed;
}

// -------------------------------------------------------------------------
// Repair Operators (0: Greedy Farey-6, 1: Random, 2: Pool)
// -------------------------------------------------------------------------
[[nodiscard]] bool RepairGreedy(TSol &s_line, std::vector<int> &removed,
                                RkoSolver &solver) {
  std::ranges::shuffle(removed, SOLVER_RNG);
  std::array<int, 18> interval_ids{};
  std::iota(interval_ids.begin(), interval_ids.end(), 0);

  for (const int pos : removed) {
    if (SOLVER_SHOULD_STOP) {
      return false;
    }

    TSol best_sol_for_key = s_line;
    std::ranges::shuffle(interval_ids, SOLVER_RNG);

    for (int s_idx = 0; s_idx < kGreedyFareySamples; ++s_idx) {
      if (SOLVER_SHOULD_STOP) {
        s_line = best_sol_for_key;
        return false;
      }

      const int f_idx = interval_ids[s_idx];
      TSol candidate = best_sol_for_key;
      candidate.rk[pos] = randomico(kFarey7[f_idx], kFarey7[f_idx + 1]);
      solver.decodeSolution(candidate);

      if (candidate.ofv < best_sol_for_key.ofv) {
        best_sol_for_key = candidate;
      }
    }
    s_line = best_sol_for_key;
  }
  return true;
}

[[nodiscard]] bool RepairKeys(TSol &s_line, std::vector<int> &removed, int op,
                              RkoSolver &solver) {
  if (op == 0) {
    return RepairGreedy(s_line, removed, solver);
  }

  if (op == 1) {
    for (const int pos : removed) {
      s_line.rk[pos] = randomico(0.0, 1.0);
    }
    solver.decodeSolution(s_line);
    return !SOLVER_SHOULD_STOP;
  }

  // Pool repair
  if (const auto elite = SampleRandomEliteFromPool();
      elite.has_value() && elite->rk.size() >= s_line.rk.size()) {
    for (const int pos : removed) {
      s_line.rk[pos] = elite->rk[pos];
    }
  } else {
    for (const int pos : removed) {
      s_line.rk[pos] = randomico(0.0, 1.0);
    }
  }
  solver.decodeSolution(s_line);
  return !SOLVER_SHOULD_STOP;
}

void RunAlnsCoolingCycle(TSol &s, TSol &s_best, const AlnsParams &params,
                         AlnsState &state, bool first_cycle, int &cycle_improv,
                         RkoSolver &solver, const TRunData &runData) {
  const int dim = solver.getProblemDimension();
  double temperature = first_cycle ? params.t0 : (kReannealFactor * params.t0);
  cycle_improv = 0;

  while (temperature > kFinalTemp &&
         state.current_time < GetEffectiveCycleTime(runData) &&
         !SOLVER_SHOULD_STOP) {
    const int k_min =
        std::clamp(static_cast<int>(std::ceil(params.beta_min * dim)), 1, dim);
    const int k_max = std::clamp(
        static_cast<int>(std::ceil(params.beta_max * dim)), k_min, dim);
    const int k_destroy = irandomico(k_min, k_max);

    const int d_op = state.destroy_ops.selectRoulette();
    const int r_op = state.repair_ops.selectRoulette();

    TSol s_cand = s;
    std::vector<int> removed = DestroyKeys(s_cand, d_op, k_destroy, dim);
    if (!RepairKeys(s_cand, removed, r_op, solver)) {
      break;
    }

    // Selective RVND intensification (Doc v3 Algorithm 25 line 8)
    const bool promising =
        (s_cand.ofv < s.ofv) ||
        (state.avg_delta > 0.0 &&
         (s_cand.ofv - s_best.ofv) <= state.avg_delta);
    if (promising && !SOLVER_SHOULD_STOP) {
      RVND(s_cand, solver, runData.strategy, state.rk_order);
    }

    if (SOLVER_SHOULD_STOP) {
      break;
    }

    const double delta = s_cand.ofv - s.ofv;
    const double abs_delta = std::abs(delta);
    if (abs_delta > 0.0) {
      state.avg_delta = (state.avg_delta == 0.0)
                            ? abs_delta
                            : (0.99 * state.avg_delta + 0.01 * abs_delta);
    }

    bool accepted = false;
    bool improved_current = false;
    bool improved_best = false;

    if (delta <= 0.0) {
      accepted = true;
      improved_current = (delta < 0.0);
    } else if (state.avg_delta > 0.0) {
      const double denom = std::max(1e-12, temperature * state.avg_delta);
      if (randomico(0.0, 1.0) < std::exp(-delta / denom)) {
        accepted = true;
      }
    }

    if (accepted) {
      s = s_cand;
      if (s.ofv < s_best.ofv) {
        state.delta_ql =
            std::max(state.delta_ql, ComputeDelta(s_best.ofv, s.ofv));
        s_best = s;
        improved_best = true;
        cycle_improv = 1;

        if (runData.debug > 0) {
          std::cout << "[DEBUG][MH] ALNS encontrou nova melhor solucao: ofv="
                    << s_best.ofv << std::endl;
        }
        UpdatePoolSolutions(s_best, state.method, runData.debug,
                            runData.poolUpdateMethod);
      }
    }

    double step_score = 0.0;
    if (improved_best) {
      step_score = kScoreBest;
    } else if (improved_current) {
      step_score = kScoreBetter;
    } else if (accepted && delta > 0.0) {
      step_score = kScoreAccepted;
    }

    state.destroy_ops.recordStep(d_op, step_score);
    state.repair_ops.recordStep(r_op, step_score);
    state.step_count++;

    if (state.step_count % kSegmentLength == 0) {
      state.destroy_ops.updateWeights();
      state.repair_ops.updateWeights();
    }

    // Controlled information exchange via Nelder-Mead
    state.current_time =
        static_cast<float>(get_time_in_seconds() - state.start_time_mh);
    if (const double delta_t_nm = state.current_time - state.last_nm_time;
        (improved_best && delta_t_nm >= state.tau_min_nm_sec) ||
        (delta_t_nm >= state.tau_max_nm_sec)) {
      NelderMeadSearch(s, solver);
      state.current_time =
          static_cast<float>(get_time_in_seconds() - state.start_time_mh);
      state.last_nm_time = state.current_time;

      if (s.ofv < s_best.ofv) {
        state.delta_ql =
            std::max(state.delta_ql, ComputeDelta(s_best.ofv, s.ofv));
        s_best = s;
        cycle_improv = 1;
        if (runData.debug > 0) {
          std::cout << "[DEBUG][MH] ALNS (NM) encontrou nova melhor solucao: ofv="
                    << s_best.ofv << std::endl;
        }
        UpdatePoolSolutions(s_best, state.method, runData.debug,
                            runData.poolUpdateMethod);
      }
    }

    temperature *= params.alpha;
    state.current_time =
        static_cast<float>(get_time_in_seconds() - state.start_time_mh);
  }
}

} // namespace

// =========================================================================
// MAIN ALGORITHM: ALNS (Adaptive Large Neighborhood Search - Doc v3 Alg. 25)
// =========================================================================
void ALNS(const rkolib::core::TRunData &runData, rkolib::RkoSolver &solver) {
  const char *method = "ALNS";
  const int dim = solver.getProblemDimension();

  AlnsParams params;
  AlnsState state;
  state.start_time_mh = get_time_in_seconds();
  state.tau_min_nm_sec =
      static_cast<double>(runData.tauMinNM) * runData.MAXTIME;
  state.tau_max_nm_sec =
      static_cast<double>(runData.tauMaxNM) * runData.MAXTIME;
  state.rk_order.resize(dim);
  std::iota(state.rk_order.begin(), state.rk_order.end(), 0);

  // Q-Learning state
  std::vector<TState> S;
  const int num_par = 4;
  int num_states = 0;
  double epsilon = 0.95;
  double lf = 0.0;
  double df = 0.8;
  int st = 0;
  int at = 0;

  std::vector<std::vector<double>> parameters(num_par);
  readParametersYaml(method, runData.control, parameters, num_par);

  if (runData.control == 0) {
    if (!parameters[0].empty()) {
      params.beta_min = static_cast<float>(parameters[0][0]);
    }
    if (!parameters[1].empty()) {
      params.beta_max = static_cast<float>(parameters[1][0]);
    }
    if (!parameters[2].empty()) {
      params.t0 = parameters[2][0];
    }
    if (!parameters[3].empty()) {
      params.alpha = parameters[3][0];
    }
  } else if (runData.control == 1) {
    CreateStates(parameters, num_states, num_par, S);
    if (runData.qtableLoad == 1) {
      LoadQTable(S, method);
    }

    if (!S.empty()) {
      st = irandomico(0, num_states - 1);
      params.beta_min = static_cast<float>(S[st].par[0]);
      params.beta_max = static_cast<float>(S[st].par[1]);
      params.t0 = S[st].par[2];
      params.alpha = S[st].par[3];
    }
  }

  if (params.beta_min > params.beta_max) {
    std::swap(params.beta_min, params.beta_max);
  }

  if (runData.debug > 0) {
    std::cout << "[DEBUG][MH] ALNS iniciado. betaMin=" << params.beta_min
              << ", betaMax=" << params.beta_max << ", T0=" << params.t0
              << ", alpha=" << params.alpha << std::endl;
  }

  TSol s;
  CreateInitialSolutions(s, dim);
  solver.decodeSolution(s);
  TSol s_best = s;
  UpdatePoolSolutions(s_best, method, runData.debug, runData.poolUpdateMethod);

  bool first_cycle = true;

  while (state.current_time < GetEffectiveCycleTime(runData) &&
         !SOLVER_SHOULD_STOP) {
    // Q-Learning Pre-Cycle Action (1 decision per annealing cycle)
    if (runData.control == 1 && !S.empty()) {
      if (first_cycle) {
        SetQLParameter(epsilon, lf, df, GetEffectiveCycleTime(runData),
                       state.current_time, 0.0f, 0.1);
        at = FindKeepActionIndex(S, st);
      } else {
        SetQLParameter(epsilon, lf, df, GetEffectiveCycleTime(runData),
                       state.current_time, static_cast<float>(state.delta_ql),
                       0.1);
        state.delta_ql = 0.0;
        at = ChooseAction(S, st, epsilon);
        if (at >= 0 && at < static_cast<int>(S[st].Ai.size())) {
          const int i_curr = S[st].Ai[at];
          params.beta_min = static_cast<float>(S[i_curr].par[0]);
          params.beta_max = static_cast<float>(S[i_curr].par[1]);
          params.t0 = S[i_curr].par[2];
          params.alpha = S[i_curr].par[3];
        }
      }
      if (params.beta_min > params.beta_max) {
        std::swap(params.beta_min, params.beta_max);
      }
    }

    int cycle_improv = 0;
    RunAlnsCoolingCycle(s, s_best, params, state, first_cycle, cycle_improv,
                        solver, runData);
    first_cycle = false;

    if (runData.control == 1 && !S.empty()) {
      const double reward = cycle_improv ? 1.0 : 0.0;
      UpdateQValue(S, st, at, reward, lf, df);
    }

    // Diversification from Elite Pool if cycle did not improve s_best
    if (!cycle_improv && !SOLVER_SHOULD_STOP) {
      if (const auto elite = SampleRandomEliteFromPool(); elite.has_value()) {
        s = *elite;
      } else {
        s = s_best;
        ShakeSolution(s, 0.3f, 0.3f, dim);
        solver.decodeSolution(s);
      }
    }

    state.current_time =
        static_cast<float>(get_time_in_seconds() - state.start_time_mh);
  }

  if (runData.control == 1 && runData.qtableSave == 1 && !S.empty()) {
    SaveQTable(S, st, method);
  }

  if (runData.debug > 0) {
    std::cout << "[DEBUG][MH] ALNS finalizado. Passos=" << state.step_count
              << ", Melhor OFV=" << s_best.ofv << std::endl;
  }
}

} // namespace rkolib::mh

