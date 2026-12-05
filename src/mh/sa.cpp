#include "rkolib/mh/sa.hpp"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <numeric>
#include <optional>
#include <string_view>
#include <vector>

#include "rkolib/core/method.hpp"
#include "rkolib/core/qlearning.hpp"
#include "rkolib/core/solver.hpp"

namespace rkolib::mh {

using namespace rkolib::core;

namespace {

static constexpr double kFinalTemp = 0.01;
static constexpr double kReannealFactor = 0.5;

struct SaParams {
  int sa_max = 100;
  double alpha_sa = 0.97;
  float beta_min = 0.01f;
  float beta_max = 0.05f;
  double t0 = 1.0;
};

struct SaState {
  double avg_delta = 0.0;
  double delta_q = 0.0;
  double start_time_mh = 0.0;
  double last_nm_time = 0.0;
  double tau_min_nm_sec = 0.0;
  double tau_max_nm_sec = 0.0;
  float current_time = 0.0f;
  std::vector<int> rk_order;
  std::string_view method = "SA";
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

[[nodiscard]] bool RunSaCoolingCycle(TSol &s, TSol &s_best,
                                     const SaParams &params, SaState &state,
                                     bool first_cycle, int &cycle_improv,
                                     RkoSolver &solver,
                                     const TRunData &runData) {
  const int dim = solver.getProblemDimension();
  double temperature = first_cycle ? params.t0 : (kReannealFactor * params.t0);
  cycle_improv = 0;
  bool evaluated_any = false;

  while (temperature > kFinalTemp &&
         state.current_time < GetEffectiveCycleTime(runData) &&
         !SOLVER_SHOULD_STOP) {
    bool level_improved_best = false;

    for (int it = 0; it < params.sa_max; ++it) {
      if (SOLVER_SHOULD_STOP) {
        break;
      }

      TSol s_viz = s;
      ShakeSolution(s_viz, params.beta_min, params.beta_max, dim);
      solver.decodeSolution(s_viz);
      evaluated_any = true;

      const double delta = s_viz.ofv - s.ofv;
      const double abs_delta = std::abs(delta);
      if (abs_delta > 0.0) {
        state.avg_delta = (state.avg_delta == 0.0)
                              ? abs_delta
                              : (0.99 * state.avg_delta + 0.01 * abs_delta);
      }

      if (delta <= 0.0) {
        s = s_viz;
        if (s.ofv < s_best.ofv) {
          state.delta_q =
              std::max(state.delta_q, ComputeDelta(s_best.ofv, s.ofv));
          s_best = s;
          level_improved_best = true;
          cycle_improv = 1;
          if (runData.debug > 0) {
            std::cout << "[DEBUG][MH] SA encontrou nova melhor solucao: ofv="
                      << s_best.ofv << std::endl;
          }
          UpdatePoolSolutions(s_best, state.method, runData.debug,
                              runData.poolUpdateMethod);
        }
      } else if (state.avg_delta > 0.0) {
        const double denom = std::max(1e-12, temperature * state.avg_delta);
        if (randomico(0.0, 1.0) < std::exp(-delta / denom)) {
          s = s_viz;
        }
      }
    }

    if (SOLVER_SHOULD_STOP) {
      break;
    }

    // Post-level intensification (Doc v3 Algorithm 19 lines 13-14)
    if (level_improved_best) {
      TSol s_ls = s_best;
      RVND(s_ls, solver, runData.strategy, state.rk_order);
      if (s_ls.ofv < s_best.ofv) {
        state.delta_q =
            std::max(state.delta_q, ComputeDelta(s_best.ofv, s_ls.ofv));
        s_best = s_ls;
        if (runData.debug > 0) {
          std::cout << "[DEBUG][MH] SA (RVND) encontrou nova melhor solucao: ofv="
                    << s_best.ofv << std::endl;
        }
        UpdatePoolSolutions(s_best, state.method, runData.debug,
                            runData.poolUpdateMethod);
      }
      s = s_best;
    }

    // Controlled information exchange via Nelder-Mead (Algorithm 19 line 15)
    state.current_time =
        static_cast<float>(get_time_in_seconds() - state.start_time_mh);
    if (const double delta_t_nm = state.current_time - state.last_nm_time;
        (level_improved_best && delta_t_nm >= state.tau_min_nm_sec) ||
        (delta_t_nm >= state.tau_max_nm_sec)) {
      NelderMeadSearch(s, solver);
      state.current_time =
          static_cast<float>(get_time_in_seconds() - state.start_time_mh);
      state.last_nm_time = state.current_time;

      if (s.ofv < s_best.ofv) {
        state.delta_q =
            std::max(state.delta_q, ComputeDelta(s_best.ofv, s.ofv));
        s_best = s;
        cycle_improv = 1;
        if (runData.debug > 0) {
          std::cout << "[DEBUG][MH] SA (NM) encontrou nova melhor solucao: ofv="
                    << s_best.ofv << std::endl;
        }
        UpdatePoolSolutions(s_best, state.method, runData.debug,
                            runData.poolUpdateMethod);
      }
    }

    temperature *= params.alpha_sa;
    state.current_time =
        static_cast<float>(get_time_in_seconds() - state.start_time_mh);
  }

  return evaluated_any;
}

} // namespace

// =========================================================================
// MAIN ALGORITHM: SA (Simulated Annealing with Relative Temperature - Alg. 19)
// =========================================================================
void SA(const rkolib::core::TRunData &runData, rkolib::RkoSolver &solver) {
  const char *method = "SA";
  const int dim = solver.getProblemDimension();

  SaParams params;
  SaState state;
  state.start_time_mh = get_time_in_seconds();
  state.tau_min_nm_sec =
      static_cast<double>(runData.tauMinNM) * runData.MAXTIME;
  state.tau_max_nm_sec =
      static_cast<double>(runData.tauMaxNM) * runData.MAXTIME;
  state.rk_order.resize(dim);
  std::iota(state.rk_order.begin(), state.rk_order.end(), 0);

  // Q-Learning parameters
  std::vector<TState> S;
  const int num_par = 5;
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
      params.sa_max = static_cast<int>(parameters[0][0]);
    }
    if (!parameters[1].empty()) {
      params.alpha_sa = parameters[1][0];
    }
    if (!parameters[2].empty()) {
      params.beta_min = static_cast<float>(parameters[2][0]);
    }
    if (!parameters[3].empty()) {
      params.beta_max = static_cast<float>(parameters[3][0]);
    }
    if (!parameters[4].empty()) {
      params.t0 = parameters[4][0];
    }
  } else if (runData.control == 1) {
    CreateStates(parameters, num_states, num_par, S);
    if (runData.qtableLoad == 1) {
      LoadQTable(S, method);
    }

    if (!S.empty()) {
      st = irandomico(0, num_states - 1);
      params.sa_max = static_cast<int>(S[st].par[0]);
      params.alpha_sa = S[st].par[1];
      params.beta_min = static_cast<float>(S[st].par[2]);
      params.beta_max = static_cast<float>(S[st].par[3]);
      params.t0 = S[st].par[4];
    }
  }

  if (params.beta_min > params.beta_max) {
    std::swap(params.beta_min, params.beta_max);
  }

  if (runData.debug > 0) {
    std::cout << "[DEBUG][MH] SA iniciado. SAmax=" << params.sa_max
              << ", alpha=" << params.alpha_sa << ", betaMin=" << params.beta_min
              << ", betaMax=" << params.beta_max << ", T0=" << params.t0
              << std::endl;
  }

  TSol s;
  CreateInitialSolutions(s, dim);
  solver.decodeSolution(s);
  TSol s_best = s;
  UpdatePoolSolutions(s_best, method, runData.debug, runData.poolUpdateMethod);

  bool first_cycle = true;

  while (state.current_time < GetEffectiveCycleTime(runData) &&
         !SOLVER_SHOULD_STOP) {
    // Q-Learning Pre-Cycle Action (1 decision per cooling cycle, all 5 params)
    if (runData.control == 1 && !S.empty()) {
      if (first_cycle) {
        SetQLParameter(epsilon, lf, df, GetEffectiveCycleTime(runData),
                       state.current_time, 0.0f, 0.1);
        at = FindKeepActionIndex(S, st);
      } else {
        SetQLParameter(epsilon, lf, df, GetEffectiveCycleTime(runData),
                       state.current_time, static_cast<float>(state.delta_q),
                       0.1);
        state.delta_q = 0.0;
        at = ChooseAction(S, st, epsilon);
        if (at >= 0 && at < static_cast<int>(S[st].Ai.size())) {
          const int i_curr = S[st].Ai[at];
          params.sa_max = static_cast<int>(S[i_curr].par[0]);
          params.alpha_sa = S[i_curr].par[1];
          params.beta_min = static_cast<float>(S[i_curr].par[2]);
          params.beta_max = static_cast<float>(S[i_curr].par[3]);
          params.t0 = S[i_curr].par[4];
        }
      }
      if (params.beta_min > params.beta_max) {
        std::swap(params.beta_min, params.beta_max);
      }
    }

    int cycle_improv = 0;
    const bool evaluated_any = RunSaCoolingCycle(
        s, s_best, params, state, first_cycle, cycle_improv, solver, runData);
    first_cycle = false;

    if (runData.control == 1 && !S.empty() && evaluated_any) {
      const double reward = cycle_improv ? 1.0 : 0.0;
      UpdateQValue(S, st, at, reward, lf, df);
    }

    // Diversification from Elite Pool when cycle does not improve s_best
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
    std::cout << "[DEBUG][MH] SA finalizado. Melhor OFV=" << s_best.ofv
              << std::endl;
  }
}

} // namespace rkolib::mh
