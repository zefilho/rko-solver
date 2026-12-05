#include "rkolib/mh/ts.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <iostream>
#include <limits>
#include <numeric>
#include <ranges>
#include <span>
#include <string_view>
#include <type_traits>
#include <vector>

#include "rkolib/core/method.hpp"
#include "rkolib/core/qlearning.hpp"
#include "rkolib/core/solver.hpp"

namespace rkolib::mh {

using namespace rkolib::core;

namespace {

static constexpr int kNumMoveTypes = 5;
static constexpr int kWeightUpdateSegment = 20;
static constexpr double kReactionFactor = 0.1;
static constexpr double kMinMoveWeight = 0.05;
static constexpr double kScoreNewBest = 33.0;
static constexpr double kScoreImprovedCurrent = 9.0;
static constexpr double kScoreOther = 1.0;

enum class TsMoveType : int {
  kSwap = 0,
  kInsert = 1,
  kBlock = 2,
  kReassign = 3,
  kMirror = 4
};

struct TsMoveWeights {
  std::array<double, kNumMoveTypes> weights{};
  std::array<double, kNumMoveTypes> scores{};
  std::array<int, kNumMoveTypes> uses{};

  TsMoveWeights() { weights.fill(1.0); }

  [[nodiscard]] TsMoveType selectRoulette() const {
    double total = 0.0;
    for (const double w : weights) {
      total += w;
    }
    if (total <= 0.0) {
      return static_cast<TsMoveType>(irandomico(0, kNumMoveTypes - 1));
    }

    const double r = randomico(0.0, total);
    double acc = 0.0;
    for (int i = 0; i < kNumMoveTypes; ++i) {
      acc += weights[i];
      if (r <= acc) {
        return static_cast<TsMoveType>(i);
      }
    }
    return static_cast<TsMoveType>(kNumMoveTypes - 1);
  }

  void record(TsMoveType move, double score) {
    const auto idx = static_cast<std::underlying_type_t<TsMoveType>>(move);
    if (idx >= 0 && idx < kNumMoveTypes) {
      scores[idx] += score;
      uses[idx] += 1;
    }
  }

  void update() {
    for (int i = 0; i < kNumMoveTypes; ++i) {
      if (uses[i] > 0) {
        const double avg = scores[i] / static_cast<double>(uses[i]);
        weights[i] = std::max(
            kMinMoveWeight,
            (1.0 - kReactionFactor) * weights[i] + kReactionFactor * avg);
      }
      scores[i] = 0.0;
      uses[i] = 0;
    }
  }
};

struct TsCandidate {
  TSol sol;
  TsMoveType move_type = TsMoveType::kSwap;
  std::vector<int> changed_keys;
};

struct TsParams {
  int max_no_improvement = 1000;
  int tabu_tenure = 20;
  double neighborhood_size = 0.50;
  float beta_min = 0.05f;
  float beta_max = 0.25f;
};

[[nodiscard]] TsCandidate GenerateTsNeighbor(const TSol &s,
                                             std::span<const int> pi,
                                             TsMoveType move_type, int dim) {
  TsCandidate cand;
  cand.sol = s;
  cand.move_type = move_type;

  using enum TsMoveType;
  switch (move_type) {
  case kSwap: {
    if (dim < 2) {
      const int i = 0;
      cand.sol.rk[i] = randomico(0.0, 1.0);
      cand.changed_keys = {i};
      break;
    }
    const int i = irandomico(0, dim - 1);
    int j = irandomico(0, dim - 2);
    if (j >= i) {
      ++j;
    }
    std::swap(cand.sol.rk[i], cand.sol.rk[j]);
    cand.changed_keys = {i, j};
    break;
  }
  case kInsert: {
    if (dim < 2) {
      cand.sol.rk[0] = randomico(0.0, 1.0);
      cand.changed_keys = {0};
      break;
    }
    const int p = irandomico(0, dim - 1);
    const int key_idx = pi[p];
    int q = irandomico(0, dim);
    while (q == p || q == p + 1) {
      q = irandomico(0, dim);
    }

    if (q == 0) {
      cand.sol.rk[key_idx] = 0.5 * s.rk[pi[0]];
    } else if (q == dim) {
      cand.sol.rk[key_idx] = 0.5 * (s.rk[pi[dim - 1]] + 0.9999999);
    } else {
      cand.sol.rk[key_idx] = 0.5 * (s.rk[pi[q - 1]] + s.rk[pi[q]]);
    }
    cand.changed_keys = {key_idx};
    break;
  }
  case kBlock: {
    if (dim < 2) {
      cand.sol.rk[0] = randomico(0.0, 1.0);
      cand.changed_keys = {0};
      break;
    }
    const int max_block =
        std::min(dim, std::max(2, static_cast<int>(0.2 * dim)));
    const int len = irandomico(2, max_block);
    const int start = irandomico(0, dim - len);

    cand.changed_keys.reserve(len);
    for (int t = 0; t < len; ++t) {
      cand.changed_keys.push_back(pi[start + t]);
    }
    for (int left = 0, right = len - 1; left < right; ++left, --right) {
      std::swap(cand.sol.rk[pi[start + left]], cand.sol.rk[pi[start + right]]);
    }
    break;
  }
  case kReassign: {
    const int i = irandomico(0, dim - 1);
    if (randomico(0.0, 1.0) < 0.5) {
      cand.sol.rk[i] = randomico(0.0, 1.0);
    } else {
      cand.sol.rk[i] = ReflectKey(s.rk[i] + randomico(-0.1, 0.1));
    }
    cand.changed_keys = {i};
    break;
  }
  case kMirror: {
    const int i = irandomico(0, dim - 1);
    cand.sol.rk[i] = (s.rk[i] > 1e-5) ? (1.0 - s.rk[i]) : 0.99999;
    cand.changed_keys = {i};
    break;
  }
  }

  return cand;
}

[[nodiscard]] bool ExploreTsNeighborhood(const TSol &s, const TSol &s_best,
                                         const TsParams &params,
                                         const TsMoveWeights &move_weights,
                                         std::span<const int> tabu,
                                         int iteration, TsCandidate &chosen,
                                         RkoSolver &solver) {
  const int dim = solver.getProblemDimension();
  std::vector<int> pi(dim);
  std::iota(pi.begin(), pi.end(), 0);
  std::ranges::sort(pi, [&s](int a, int b) { return s.rk[a] < s.rk[b]; });

  const int num_neighbors =
      std::max(1, static_cast<int>(std::ceil(params.neighborhood_size * dim)));

  TsCandidate best_non_tabu;
  best_non_tabu.sol.ofv = std::numeric_limits<double>::infinity();
  bool has_non_tabu = false;

  TsCandidate best_tabu;
  best_tabu.sol.ofv = std::numeric_limits<double>::infinity();
  bool has_tabu = false;

  for (int v = 0; v < num_neighbors; ++v) {
    if (SOLVER_SHOULD_STOP) {
      return false;
    }

    const TsMoveType move_type = move_weights.selectRoulette();
    TsCandidate cand = GenerateTsNeighbor(s, pi, move_type, dim);
    solver.decodeSolution(cand.sol);

    const bool any_key_tabu = std::ranges::any_of(
        cand.changed_keys, [&](int idx) { return tabu[idx] > iteration; });
    const bool is_tabu = any_key_tabu && !(cand.sol.ofv < s_best.ofv);

    if (!is_tabu) {
      if (!has_non_tabu || cand.sol.ofv < best_non_tabu.sol.ofv) {
        best_non_tabu = std::move(cand);
        has_non_tabu = true;
      }
    } else {
      if (!has_tabu || cand.sol.ofv < best_tabu.sol.ofv) {
        best_tabu = std::move(cand);
        has_tabu = true;
      }
    }
  }

  if (has_non_tabu) {
    chosen = std::move(best_non_tabu);
    return true;
  }
  if (has_tabu) {
    chosen = std::move(best_tabu);
    return true;
  }
  return false;
}

} // namespace

// =========================================================================
// MAIN ALGORITHM: TS (Tabu Search with Adaptive Moves - Doc v3 Alg. 26)
// =========================================================================
void TS(const TRunData &runData, RkoSolver &solver) {
  const char *method = "TS";
  const int dim = solver.getProblemDimension();

  TsParams params;
  TsMoveWeights move_weights;

  const double start_time_mh = get_time_in_seconds();
  float current_time = 0.0f;

  std::vector<int> rk_order(dim);
  std::iota(rk_order.begin(), rk_order.end(), 0);

  // Q-Learning parameters
  std::vector<TState> S;
  const int num_par = 5;
  int num_states = 0;
  double epsilon = 0.95;
  double lf = 0.0;
  double df = 0.8;
  double delta = 0.0;
  int st = 0;
  int at = 0;

  std::vector<std::vector<double>> parameters(num_par);
  readParametersYaml(method, runData.control, parameters, num_par);

  if (runData.control == 0) {
    if (!parameters[0].empty()) {
      params.max_no_improvement = static_cast<int>(parameters[0][0]);
    }
    if (!parameters[1].empty()) {
      params.tabu_tenure = static_cast<int>(parameters[1][0]);
    }
    if (!parameters[2].empty()) {
      params.neighborhood_size = parameters[2][0];
    }
    if (!parameters[3].empty()) {
      params.beta_min = static_cast<float>(parameters[3][0]);
    }
    if (!parameters[4].empty()) {
      params.beta_max = static_cast<float>(parameters[4][0]);
    }
  } else if (runData.control == 1) {
    CreateStates(parameters, num_states, num_par, S);
    if (runData.qtableLoad == 1) {
      LoadQTable(S, method);
    }

    if (!S.empty()) {
      st = irandomico(0, num_states - 1);
      params.max_no_improvement = static_cast<int>(S[st].par[0]);
      params.tabu_tenure = static_cast<int>(S[st].par[1]);
      params.neighborhood_size = S[st].par[2];
      params.beta_min = static_cast<float>(S[st].par[3]);
      params.beta_max = static_cast<float>(S[st].par[4]);
    }
  }

  if (params.beta_min > params.beta_max) {
    std::swap(params.beta_min, params.beta_max);
  }

  if (runData.debug > 0) {
    std::cout << "[DEBUG][MH] TS iniciado. maxNoImp="
              << params.max_no_improvement
              << ", tenure=" << params.tabu_tenure
              << ", nu=" << params.neighborhood_size << std::endl;
  }

  TSol s;
  CreateInitialSolutions(s, dim);
  solver.decodeSolution(s);
  TSol s_best = s;
  UpdatePoolSolutions(s_best, method, runData.debug, runData.poolUpdateMethod);

  std::vector<int> tabu(dim, 0);
  int iteration = 0;
  int no_improvement = 0;

  double last_nm_time = 0.0;
  const double tau_min_nm_sec =
      static_cast<double>(runData.tauMinNM) * runData.MAXTIME;
  const double tau_max_nm_sec =
      static_cast<double>(runData.tauMaxNM) * runData.MAXTIME;

  while (current_time < GetEffectiveCycleTime(runData) &&
         !SOLVER_SHOULD_STOP) {
    ++iteration;
    int improv = 0;

    // Q-Learning Pre-Action (1 decision per iteration)
    if (runData.control == 1 && !S.empty()) {
      SetQLParameter(epsilon, lf, df, GetEffectiveCycleTime(runData),
                     current_time, static_cast<float>(delta), 0.1);
      delta = 0.0;

      at = ChooseAction(S, st, epsilon);
      if (at >= 0 && at < static_cast<int>(S[st].Ai.size())) {
        const int i_curr = S[st].Ai[at];
        params.max_no_improvement = static_cast<int>(S[i_curr].par[0]);
        params.tabu_tenure = static_cast<int>(S[i_curr].par[1]);
        params.neighborhood_size = S[i_curr].par[2];
        params.beta_min = static_cast<float>(S[i_curr].par[3]);
        params.beta_max = static_cast<float>(S[i_curr].par[4]);
        if (params.beta_min > params.beta_max) {
          std::swap(params.beta_min, params.beta_max);
        }
      }
    }

    TsCandidate chosen;
    if (!ExploreTsNeighborhood(s, s_best, params, move_weights, tabu, iteration,
                               chosen, solver)) {
      break;
    }

    const double prev_ofv = s.ofv;
    s = std::move(chosen.sol);

    const int max_tenure_cap = std::max(1, static_cast<int>(0.25 * dim));
    const int effective_tenure = std::min(params.tabu_tenure, max_tenure_cap);
    for (const int idx : chosen.changed_keys) {
      tabu[idx] = iteration + effective_tenure;
    }

    // Intensification on a COPY when new global best is found (Alg. 26 lines 9-10)
    if (s.ofv < s_best.ofv) {
      TSol candidate_best = s;
      RVND(candidate_best, solver, runData.strategy, rk_order);
      delta = std::max(delta, ComputeDelta(s_best.ofv, candidate_best.ofv));
      s_best = std::move(candidate_best);
      improv = 1;
      if (runData.debug > 0) {
        std::cout << "[DEBUG][MH] TS encontrou nova melhor solucao na iteracao "
                  << iteration << ": ofv=" << s_best.ofv << std::endl;
      }
      UpdatePoolSolutions(s_best, method, runData.debug,
                          runData.poolUpdateMethod);
    }

    // Adaptive move weights (Algorithm 26 line 11 & Table 4)
    double move_score = kScoreOther;
    if (improv == 1) {
      move_score = kScoreNewBest;
    } else if (s.ofv < prev_ofv) {
      move_score = kScoreImprovedCurrent;
    }
    move_weights.record(chosen.move_type, move_score);
    if (iteration % kWeightUpdateSegment == 0) {
      move_weights.update();
    }

    // Controlled information exchange via Nelder-Mead (Algorithm 26 line 12)
    current_time = static_cast<float>(get_time_in_seconds() - start_time_mh);
    if (const double delta_t_nm = current_time - last_nm_time;
        (improv && delta_t_nm >= tau_min_nm_sec) ||
        (delta_t_nm >= tau_max_nm_sec)) {
      NelderMeadSearch(s, solver);
      current_time = static_cast<float>(get_time_in_seconds() - start_time_mh);
      last_nm_time = current_time;

      if (s.ofv < s_best.ofv) {
        delta = std::max(delta, ComputeDelta(s_best.ofv, s.ofv));
        s_best = s;
        improv = 1;
        if (runData.debug > 0) {
          std::cout << "[DEBUG][MH] TS (NM) encontrou nova melhor solucao: ofv="
                    << s_best.ofv << std::endl;
        }
        UpdatePoolSolutions(s_best, method, runData.debug,
                            runData.poolUpdateMethod);
      }
    }

    // Stagnation check & Shaking diversification (Algorithm 26 lines 13-16)
    no_improvement = improv ? 0 : (no_improvement + 1);
    if (no_improvement >= params.max_no_improvement) {
      ShakeSolution(s, params.beta_min, params.beta_max, dim);
      solver.decodeSolution(s);
      std::ranges::fill(tabu, 0);
      no_improvement = 0;

      if (s.ofv < s_best.ofv) {
        delta = std::max(delta, ComputeDelta(s_best.ofv, s.ofv));
        s_best = s;
        improv = 1;
        UpdatePoolSolutions(s_best, method, runData.debug,
                            runData.poolUpdateMethod);
      }
    }

    // Q-Learning Update (Binary reward)
    if (runData.control == 1 && !S.empty()) {
      const double reward = improv ? 1.0 : 0.0;
      UpdateQValue(S, st, at, reward, lf, df);
    }

    current_time = static_cast<float>(get_time_in_seconds() - start_time_mh);
  }

  if (runData.control == 1 && runData.qtableSave == 1 && !S.empty()) {
    SaveQTable(S, st, method);
  }

  if (runData.debug > 0) {
    std::cout << "[DEBUG][MH] TS finalizado. Iteracoes=" << iteration
              << ", Melhor OFV=" << s_best.ofv << std::endl;
  }
}

} // namespace rkolib::mh
