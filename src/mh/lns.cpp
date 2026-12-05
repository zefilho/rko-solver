#include "rkolib/mh/lns.hpp"

#include <algorithm>
#include "rkolib/core/method.hpp"
#include "rkolib/core/qlearning.hpp"
#include "rkolib/core/solver.hpp"

namespace rkolib::mh {

using namespace rkolib::core;

// -------------------------------------------------------------------------
// Helper Function: fareySequence
// -------------------------------------------------------------------------
static void fareySequence(int num, std::vector<double> &F) {
  int a = 0, b = 1, c = 1, d = num;

  F.push_back((double)a / b);

  while (c <= num) {
    int k = (num + b) / d;
    int temp_a = a, temp_b = b;
    a = c;
    b = d;
    c = k * c - temp_a;
    d = k * d - temp_b;

    if (a != b) {
      F.push_back((double)a / b);
    } else {
      F.push_back(((double)a / b) - 0.00001);
    }
  }
}

// -------------------------------------------------------------------------
// Helper Function: FindBestFareyInterval
// -------------------------------------------------------------------------
static bool FindBestFareyInterval(TSol &sLine, int pos, const std::vector<double> &F,
                                  double &OFVbest, double &rkBest,
                                  RkoSolver &solver, const TRunData &runData) {
  for (int j = 0; j < (int)F.size() - 1; j++) {
    if (SOLVER_SHOULD_STOP) {
      if (runData.debug > 0) {
        std::cout << "[DEBUG][MH] LNS interrompido via SOLVER_SHOULD_STOP." << std::endl;
      }
      return false;
    }

    sLine.rk[pos] = randomico(F[j], F[j + 1]);
    solver.decodeSolution(sLine);

    if (sLine.ofv < OFVbest) {
      OFVbest = sLine.ofv;
      rkBest = sLine.rk[pos];
    }
  }
  return true;
}

// -------------------------------------------------------------------------
// Helper Function: RepairSolution
// -------------------------------------------------------------------------
static bool RepairSolution(TSol &sLine, int intensity,
                           const std::vector<int> &RKorder,
                           const std::vector<double> &F,
                           RkoSolver &solver, const TRunData &runData) {
  for (int k = 0; k < intensity; k++) {
    int pos = RKorder[k];
    double OFVbest = INFINITY;
    double rkBest = 0;

    if (!FindBestFareyInterval(sLine, pos, F, OFVbest, rkBest, solver, runData)) {
      return false;
    }

    sLine.ofv = OFVbest;
    sLine.rk[pos] = rkBest;
  }
  return true;
}

struct LnsConfig {
  double alpha_lns = 0.0;
  float beta_min = 0.0f;
  float beta_max = 0.0f;
  double tau_min_nm_sec = 0.0;
  double tau_max_nm_sec = 0.0;
  std::string_view method = "LNS";
  std::span<const double> farey{};
};

struct LnsRunState {
  double temperature = 0.0;
  int improv = 0;
  double delta = 0.0;
  int st = 0;
  int at = 0;
  double epsilon = 0.0;
  double lf = 0.0;
  double df = 0.0;
  float current_time = 0.0f;
  double start_time_mh = 0.0;
  double last_nm_time = 0.0;
  std::vector<int> rk_order;
};

// -------------------------------------------------------------------------
// Helper Function: AcceptLnsSolution
// -------------------------------------------------------------------------
static void AcceptLnsSolution(TSol &s, TSol &sBest, const TSol &sLineBest,
                              const LnsConfig &cfg, LnsRunState &state,
                              const TRunData &runData) {
  const double diff = sLineBest.ofv - s.ofv;
  if (diff <= 0) {
    s = sLineBest;

    if (s.ofv < sBest.ofv) {
      state.delta = std::max(state.delta, ComputeDelta(sBest.ofv, s.ofv));
      sBest = s;
      state.improv = 1;

      if (runData.debug > 0) {
        std::cout << "[DEBUG][MH] LNS encontrou nova melhor solucao: ofv="
                  << sBest.ofv << std::endl;
      }

      UpdatePoolSolutions(s, cfg.method, runData.debug,
                          runData.poolUpdateMethod);
    }
  } else {
    const double x = randomico(0, 1);
    if (x < std::exp(-diff / state.temperature)) {
      s = sLineBest;
    }
  }
}

// -------------------------------------------------------------------------
// Helper Function: RunLnsCoolingCycle
// -------------------------------------------------------------------------
[[nodiscard]] static bool
RunLnsCoolingCycle(TSol &s, TSol &sBest, LnsConfig &cfg, LnsRunState &state,
                   std::vector<TState> &S, RkoSolver &solver,
                   const TRunData &runData) {
  const std::vector<double> F(cfg.farey.begin(), cfg.farey.end());
  while (state.temperature > 0.01 &&
         state.current_time < GetEffectiveCycleTime(runData)) {
    state.improv = 0;
    if (runData.control == 1 && !S.empty()) {
      SetQLParameter(state.epsilon, state.lf, state.df,
                     std::max(1, static_cast<int>(std::ceil(GetEffectiveCycleTime(runData)))),
                     state.current_time, static_cast<float>(state.delta), 0.1);
      state.delta = 0.0;
      state.at = ChooseAction(S, state.st, state.epsilon);

      if (state.at >= 0 &&
          state.at < static_cast<int>(S[state.st].Ai.size())) {
        const int iCurr = S[state.st].Ai[state.at];
        cfg.beta_min = static_cast<float>(S[iCurr].par[0]);
        cfg.beta_max = static_cast<float>(S[iCurr].par[1]);
        cfg.alpha_lns = S[iCurr].par[3];
      }
    }

    TSol sLine = s;
    int intensity = irandomico(
        static_cast<int>(cfg.beta_min * solver.getProblemDimension()),
        static_cast<int>(cfg.beta_max * solver.getProblemDimension()));
    intensity = std::clamp(intensity, 1, solver.getProblemDimension());

    std::ranges::shuffle(state.rk_order, SOLVER_RNG);

    if (!RepairSolution(sLine, intensity, state.rk_order, F, solver, runData)) {
      return false;
    }

    AcceptLnsSolution(s, sBest, sLine, cfg, state, runData);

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
        state.delta = std::max(state.delta, ComputeDelta(sBest.ofv, s.ofv));
        sBest = s;
        state.improv = 1;

        if (runData.debug > 0) {
          std::cout << "[DEBUG][MH] LNS (LS) encontrou nova melhor solucao: ofv="
                    << sBest.ofv << std::endl;
        }

        UpdatePoolSolutions(s, cfg.method, runData.debug,
                            runData.poolUpdateMethod);
      }
    }

    if (runData.control == 1 && !S.empty()) {
      double R = 0.0;
      if (state.improv) {
        R = 1;
        state.improv = 0;
      } else {
        R = (std::abs(s.ofv) > 1e-9)
                ? (sBest.ofv - s.ofv) / (std::abs(s.ofv) + 1e-9)
                : 0;
      }

      UpdateQValue(S, state.st, state.at, R, state.lf, state.df);
    }

    state.temperature *= cfg.alpha_lns;

    const double end_timeMH = get_time_in_seconds();
    state.current_time = static_cast<float>(end_timeMH - state.start_time_mh);
  }
  return true;
}

// -------------------------------------------------------------------------
// Main Algorithm: LNS
// -------------------------------------------------------------------------
void LNS(const TRunData &runData, RkoSolver &solver) {
  const char *method = "LNS";
  double T0 = 0;        // initial temperature
  double alphaLNS = 0;  // cool rate
  double betaMin = 0.0; // minimum perturbation
  double betaMax = 0.0; // maximum perturbation
  int reanneling = 0;   // reanneling flag

  TSol s;
  TSol sBest;

  float currentTime = 0;
  int improv = 0;

  double start_timeMH = get_time_in_seconds();

  std::vector<int> RKorder(solver.getProblemDimension());
  std::iota(RKorder.begin(), RKorder.end(), 0);

  // ---------------------------------------------------------------------
  // Q-Learning parameters
  // ---------------------------------------------------------------------
  std::vector<TState> S;
  int numPar = 0;
  int numStates = 0;
  int iCurr = 0;
  double epsilon = 0;
  double lf = 0;
  double df = 0;

  double delta = 0.0;
  int st = 0;
  int at = 0;

  numPar = 4;
  std::vector<std::vector<double>> parameters;
  parameters.resize(numPar);

  readParametersYaml(method, runData.control, parameters, numPar);

  std::vector<double> F;
  fareySequence(7, F);

  // offline control
  if (runData.control == 0) {
    if (!parameters[0].empty()) { betaMin = parameters[0][0]; }
    if (!parameters[1].empty()) { betaMax = parameters[1][0]; }
    if (!parameters[2].empty()) { T0 = parameters[2][0]; }
    if (!parameters[3].empty()) { alphaLNS = parameters[3][0]; }
  } else if (runData.control == 1) {
    CreateStates(parameters, numStates, numPar, S);
    if (runData.qtableLoad == 1) {
      LoadQTable(S, method);
    }
    epsilon = 0.95;
    delta = 0.0;

    iCurr = irandomico(0, numStates - 1);
    st = iCurr;

    if (!S.empty()) {
      betaMin = S[iCurr].par[0];
      betaMax = S[iCurr].par[1];
      T0 = S[iCurr].par[2];
      alphaLNS = S[iCurr].par[3];
    }
  }

  if (runData.debug > 0) {
    std::cout << "[DEBUG][MH] LNS iniciado. betaMin=" << betaMin << ", betaMax=" << betaMax 
              << ", T0=" << T0 << ", alphaLNS=" << alphaLNS << std::endl;
  }

  CreateInitialSolutions(s, solver.getProblemDimension());
  solver.decodeSolution(s);
  sBest = s;

  LnsConfig cfg{
      .alpha_lns = alphaLNS,
      .beta_min = static_cast<float>(betaMin),
      .beta_max = static_cast<float>(betaMax),
      .tau_min_nm_sec = static_cast<double>(runData.tauMinNM) * runData.MAXTIME,
      .tau_max_nm_sec = static_cast<double>(runData.tauMaxNM) * runData.MAXTIME,
      .method = method,
      .farey = F,
  };
  LnsRunState state{
      .temperature = T0,
      .improv = improv,
      .delta = delta,
      .st = st,
      .at = at,
      .epsilon = epsilon,
      .lf = lf,
      .df = df,
      .current_time = currentTime,
      .start_time_mh = start_timeMH,
      .last_nm_time = 0.0,
      .rk_order = std::move(RKorder),
  };

  while (state.current_time < GetEffectiveCycleTime(runData)) {
    state.temperature = (!reanneling) ? T0 : (T0 * 0.3);

    if (!RunLnsCoolingCycle(s, sBest, cfg, state, S, solver, runData)) {
      break;
    }

    reanneling = 1;
  }

  st = state.st;
  if (runData.control == 1 && runData.qtableSave == 1 && !S.empty()) {
    SaveQTable(S, st, method);
  }

  if (runData.debug > 0) {
    std::cout << "[DEBUG][MH] LNS finalizado. Melhor OFV=" << sBest.ofv << std::endl;
  }
}

} // namespace rkolib::mh