#include "rkolib/mh/sa.hpp"

#include "rkolib/core/method.hpp"
#include "rkolib/core/qlearning.hpp"
#include "rkolib/core/solver.hpp"

namespace rkolib::mh {

struct SaConfig {
  double alpha_sa = 0.0;
  float beta_min = 0.0f;
  float beta_max = 0.0f;
  int sa_max = 0;
  double math_eps = 1e-9;
  double tau_min_nm_sec = 0.0;
  double tau_max_nm_sec = 0.0;
  std::string_view method = "SA";
};

struct SaRunState {
  double temperature = 0.0;
  int iter_t = 0;
  int improv = 0;
  double delta_q = 0.0;
  int st = 0;
  int at = 0;
  double epsilon = 0.0;
  double lf = 0.0;
  double df = 0.0;
  float current_time = 0.0f;
  double start_time_mh = 0.0;
  double last_nm_time = 0.0;
};

[[nodiscard]] static bool
MetropolisStep(rkolib::core::TSol &s, rkolib::core::TSol &sBest,
               const SaConfig &cfg, SaRunState &state, double &bestOFV,
               rkolib::RkoSolver &solver,
               const rkolib::core::TRunData &runData) {
  using namespace rkolib::core;
  TSol sViz = s;
  ShakeSolution(sViz, cfg.beta_min, cfg.beta_max, solver.getProblemDimension());
  solver.decodeSolution(sViz);

  if (sViz.ofv < bestOFV) {
    bestOFV = sViz.ofv;
  }

  const double delta = sViz.ofv - s.ofv;
  bool improvedBest = false;
  if (delta < 0) {
    s = sViz;
    if (s.ofv < sBest.ofv) {
      state.delta_q = std::max(state.delta_q, ComputeDelta(sBest.ofv, s.ofv));
      sBest = s;
      improvedBest = true;
      if (runData.debug > 0) {
        std::cout << "[DEBUG][MH] SA encontrou nova melhor solucao: ofv="
                  << sBest.ofv << " (Temp=" << state.temperature << ")"
                  << std::endl;
      }
      UpdatePoolSolutions(s, cfg.method, runData.debug,
                          runData.poolUpdateMethod);
    }
  } else {
    const double x = randomico(0, 1);
    if (x < std::exp(-delta / state.temperature)) {
      s = sViz;
    }
  }
  return improvedBest;
}

[[nodiscard]] static bool
RunMetropolisEpoch(rkolib::core::TSol &s, rkolib::core::TSol &sBest,
                   const SaConfig &cfg, SaRunState &state, double &bestOFV,
                   rkolib::RkoSolver &solver,
                   const rkolib::core::TRunData &runData) {
  bool anyImprovement = false;
  while (state.iter_t < cfg.sa_max &&
         state.current_time < GetEffectiveCycleTime(runData)) {
    if (SOLVER_SHOULD_STOP) {
      if (runData.debug > 0) {
        std::cout << "[DEBUG][MH] SA interrompido via SOLVER_SHOULD_STOP."
                  << std::endl;
      }
      return anyImprovement;
    }

    state.iter_t++;
    if (MetropolisStep(s, sBest, cfg, state, bestOFV, solver, runData)) {
      anyImprovement = true;
    }
  }
  return anyImprovement;
}

[[nodiscard]] static bool
RunTemperatureLoop(rkolib::core::TSol &s, rkolib::core::TSol &sBest,
                   SaConfig &cfg, SaRunState &state,
                   std::vector<rkolib::core::TState> &S,
                   rkolib::RkoSolver &solver,
                   const rkolib::core::TRunData &runData) {
  using namespace rkolib::core;

  while (state.temperature > 0.00001 &&
         state.current_time < GetEffectiveCycleTime(runData)) {
    if (runData.control == 1 && !S.empty()) {
      SetQLParameter(state.epsilon, state.lf, state.df,
                     std::max(1, static_cast<int>(std::ceil(GetEffectiveCycleTime(runData)))),
                     state.current_time, static_cast<float>(state.delta_q),
                     0.1);
      state.delta_q = 0.0;
      state.at = ChooseAction(S, state.st, state.epsilon);

      if (state.at >= 0 &&
          state.at < static_cast<int>(S[state.st].Ai.size())) {
        const int iCurr = S[state.st].Ai[state.at];
        cfg.sa_max = static_cast<int>(S[iCurr].par[0]);
        cfg.alpha_sa = S[iCurr].par[1];
        cfg.beta_min = static_cast<float>(S[iCurr].par[2]);
        cfg.beta_max = static_cast<float>(S[iCurr].par[3]);
      }
    }

    double bestOFV = INFINITY;
    state.improv = 0;

    if (RunMetropolisEpoch(s, sBest, cfg, state, bestOFV, solver, runData)) {
      state.improv = 1;
    }

    if (SOLVER_SHOULD_STOP) {
      return false;
    }

    state.current_time =
        static_cast<float>(get_time_in_seconds() - state.start_time_mh);
    if (const double deltaT_NM = state.current_time - state.last_nm_time;
        (state.improv && deltaT_NM >= cfg.tau_min_nm_sec) ||
        (deltaT_NM >= cfg.tau_max_nm_sec)) {
      NelderMeadSearch(s, solver);
      state.current_time =
          static_cast<float>(get_time_in_seconds() - state.start_time_mh);
      state.last_nm_time = state.current_time;

      if (s.ofv < sBest.ofv) {
        state.delta_q =
            std::max(state.delta_q, ComputeDelta(sBest.ofv, s.ofv));
        sBest = s;
        state.improv = 1;

        if (runData.debug > 0) {
          std::cout << "[DEBUG][MH] SA (LS) encontrou nova melhor solucao: ofv="
                    << sBest.ofv << std::endl;
        }

        UpdatePoolSolutions(sBest, cfg.method, runData.debug,
                            runData.poolUpdateMethod);
      }
    }

    if (runData.control == 1 && !S.empty()) {
      double R = 0.0;
      if (state.improv) {
        R = 1;
        state.improv = 0;
      } else {
        R = (std::abs(bestOFV) > cfg.math_eps)
                ? (sBest.ofv - bestOFV) / (std::abs(bestOFV) + cfg.math_eps)
                : 0;
      }

      UpdateQValue(S, state.st, state.at, R, state.lf, state.df);
    }

    state.temperature *= cfg.alpha_sa;
    state.iter_t = 0;
    state.current_time =
        static_cast<float>(get_time_in_seconds() - state.start_time_mh);
  }
  return true;
}

void SA(const rkolib::core::TRunData &runData, rkolib::RkoSolver &solver) {
  using namespace rkolib::core;

  const char *method = "SA";
  TSol s;     // current solution
  TSol sBest; // best solution of SA

  double T0 = 0;         // initial temperature
  double alphaSA = 0;    // cool rate
  int SAmax = 0;         // number of iterations in a temperature T
  int IterT = 0;         // iteracao corrente
  float betaMin = 0;     // minimum perturbation
  float betaMax = 0;     // maximum perturbation
  int reanneling = 0;    // reanneling flag
  int improv = 0;        // improvement flag
  float currentTime = 0; // computational time of the search process

  double start_timeMH = get_time_in_seconds();

  std::vector<int> RKorder(solver.getProblemDimension());
  std::iota(RKorder.begin(), RKorder.end(), 0);

  // ---------------------------------------------------------------------
  // Q-Learning Parameters
  // ---------------------------------------------------------------------
  std::vector<TState> S;
  int numPar = 0;
  int numStates = 0;
  int iCurr = 0;
  double epsilon = 0;
  double lf = 0;
  double df = 0;

  const double math_eps = 1e-9;
  double delta_q = 0.0;
  int st = 0;
  int at = 0;

  numPar = 5;
  std::vector<std::vector<double>> parameters;
  parameters.resize(numPar);

  readParametersYaml(method, runData.control, parameters, numPar);

  // offline control
  if (runData.control == 0) {
    if (!parameters[0].empty()) { SAmax = (int)parameters[0][0]; }
    if (!parameters[1].empty()) { alphaSA = parameters[1][0]; }
    if (!parameters[2].empty()) { betaMin = parameters[2][0]; }
    if (!parameters[3].empty()) { betaMax = parameters[3][0]; }
    if (!parameters[4].empty()) { T0 = parameters[4][0]; }
  } else if (runData.control == 1) {
    CreateStates(parameters, numStates, numPar, S);
    if (runData.qtableLoad == 1) {
      LoadQTable(S, method);
    }
    epsilon = 0.95;
    delta_q = 0.0;

    iCurr = irandomico(0, numStates - 1);
    st = iCurr;

    if (!S.empty()) {
      SAmax = (int)S[iCurr].par[0];
      alphaSA = S[iCurr].par[1];
      betaMin = S[iCurr].par[2];
      betaMax = S[iCurr].par[3];
      T0 = S[iCurr].par[4];
    }
  }

  if (runData.debug > 0) {
    std::cout << "[DEBUG][MH] SA iniciado. SAmax=" << SAmax << ", alphaSA=" << alphaSA 
              << ", betaMin=" << betaMin << ", betaMax=" << betaMax << ", T0=" << T0 << std::endl;
  }

  CreateInitialSolutions(s, solver.getProblemDimension());
  solver.decodeSolution(s);
  sBest = s;

  // ---------------------------------------------------------------------
  // Main Loop
  // ---------------------------------------------------------------------
  SaConfig cfg{
      .alpha_sa = alphaSA,
      .beta_min = betaMin,
      .beta_max = betaMax,
      .sa_max = SAmax,
      .math_eps = math_eps,
      .tau_min_nm_sec = static_cast<double>(runData.tauMinNM) * runData.MAXTIME,
      .tau_max_nm_sec = static_cast<double>(runData.tauMaxNM) * runData.MAXTIME,
      .method = method,
  };
  SaRunState state{
      .temperature = T0,
      .iter_t = IterT,
      .improv = improv,
      .delta_q = delta_q,
      .st = st,
      .at = at,
      .epsilon = epsilon,
      .lf = lf,
      .df = df,
      .current_time = currentTime,
      .start_time_mh = start_timeMH,
      .last_nm_time = 0.0,
  };

  while (state.current_time < GetEffectiveCycleTime(runData)) {
    state.iter_t = 0;
    state.temperature = (!reanneling) ? T0 : (T0 * 0.5);

    if (!RunTemperatureLoop(s, sBest, cfg, state, S, solver, runData)) {
      break;
    }

    reanneling = 1;
  }

  st = state.st;
  if (runData.control == 1 && runData.qtableSave == 1 && !S.empty()) {
    SaveQTable(S, st, method);
  }

  if (runData.debug > 0) {
    std::cout << "[DEBUG][MH] SA finalizado. Melhor OFV=" << sBest.ofv << std::endl;
  }
}

} // namespace rkolib::mh