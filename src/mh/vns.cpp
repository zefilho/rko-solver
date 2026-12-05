#include "rkolib/mh/vns.hpp"

#include "rkolib/core/method.hpp"
#include "rkolib/core/qlearning.hpp"
#include "rkolib/core/solver.hpp"
#include <limits>

namespace rkolib::mh {

struct VnsStepState {
  int k = 1;
  int iter = 0;
  int iter_melhora = 0;
  int iter_improv = 0;
  double delta = 0.0;
  std::string_view method = "VNS";
};

static void AcceptNeighborhoodSolution(core::TSol &s, core::TSol &sBest,
                                       const core::TSol &sBestLine,
                                       VnsStepState &step,
                                       const rkolib::core::TRunData &runData) {
  if (sBestLine.ofv < s.ofv) {
    s = sBestLine;
    step.k = 1;
    if (s.ofv < sBest.ofv) {
      step.delta = std::max(step.delta, core::ComputeDelta(sBest.ofv, s.ofv));
      sBest = s;
      step.iter_melhora = step.iter;
      step.iter_improv = 1;

      if (runData.debug > 0) {
        std::cout << "[DEBUG][MH] VNS encontrou nova melhor solucao na iteracao "
                  << step.iter << ": ofv=" << sBest.ofv << std::endl;
      }

      UpdatePoolSolutions(sBest, step.method, runData.debug,
                          runData.poolUpdateMethod);
    }
  } else {
    if (std::abs(sBestLine.ofv - s.ofv) < 1e-12) {
      s = sBestLine;
    }
    step.k++;
  }
}

void VNS(const rkolib::core::TRunData &runData, rkolib::RkoSolver &solver) {
  using namespace rkolib::core; // Facilita acesso a TSol, TState, etc.

  const char *method = "VNS";
  double beta = 0;      // perturbation rate
  int Iter = 0;         // current iteration
  int IterMelhora = 0;  // iteration that found the best solution
  int kMax = 0;         // number of neighborhood strutures
  double betaMin = 0.0; // intensity of perturbation

  TSol s;         // current solution
  TSol sBest;     // best solution of VNS
  TSol sLine;     // neighborhood solution
  TSol sBestLine; // best neighborhood solution

  float currentTime = 0; // computational time of the search process

  const double start_timeMH = get_time_in_seconds(); // start computational time

  std::vector<int> RKorder(
      solver.getProblemDimension()); // define a order for the neighors
  std::iota(RKorder.begin(), RKorder.end(), 0);

  // ---------------------------------------------------------------------
  // Q-Learning parameters initialization
  // ---------------------------------------------------------------------
  std::vector<TState> S; // finite state space
  int numPar = 0;        // number of parameters
  int numStates = 0;     // number of states
  int iCurr = 0;         // current (initial) state
  double epsilon = 0;    // greed choice possibility
  double lf = 0;         // learning factor
  double df = 0;         // discount factor
  double R = 0;          // reward

  double delta = 0.0; // variance used to update the parameters of the Q-Learning method
  const float epsilon_min = 0.1; // minimum epsilon
  int st = 0;                    // current state
  int at = 0;                    // current action

  // ** read file with parameter values
  numPar = 2;
  std::vector<std::vector<double>> parameters;
  parameters.resize(numPar);

  // read parameters from txt or yaml
  readParametersYaml(method, runData.control, parameters, numPar);

  // offline control
  if (runData.control == 0) {
    if (!parameters[0].empty()) {
      kMax = (int)parameters[0][0];
    }
    if (!parameters[1].empty()) {
      betaMin = parameters[1][0];
    }
  } else if (runData.control == 1) {
    // Q-Learning: create possible states of the Markov chain (Defined in qlearning.hpp)
    CreateStates(parameters, numStates, numPar, S);
    if (runData.qtableLoad == 1) {
      LoadQTable(S, method);
    }

    epsilon = 0.95;
    delta = 0.0;

    iCurr = irandomico(0, numStates - 1);
    st = iCurr;

    if (!S.empty()) {
      kMax = (int)S[iCurr].par[0];
      betaMin = S[iCurr].par[1];
    }
  }

  if (runData.debug > 0) {
    std::cout << "[DEBUG][MH] VNS iniciado. kMax=" << kMax << ", betaMin=" << betaMin << std::endl;
  }

  // ---------------------------------------------------------------------
  // Initialization
  // ---------------------------------------------------------------------
  sBest.ofv = std::numeric_limits<double>::infinity();
  for (int i = 0; i < 10; i++) {
    CreateInitialSolutions(s, solver.getProblemDimension());
    solver.decodeSolution(s);
    if (s.ofv < sBest.ofv) {
      sBest = s;
    }
  }
  s = sBest;
  UpdatePoolSolutions(sBest, method, runData.debug, runData.poolUpdateMethod);

  double lastNM_time = 0.0;
  const double tauMinNM_sec = static_cast<double>(runData.tauMinNM) * runData.MAXTIME;
  const double tauMaxNM_sec = static_cast<double>(runData.tauMaxNM) * runData.MAXTIME;

  // ---------------------------------------------------------------------
  // Main Loop
  // ---------------------------------------------------------------------
  while (currentTime < GetEffectiveCycleTime(runData)) {
    // Q-Learning Update Phase (Pre-Action)
    if (runData.control == 1 && !S.empty()) {
      SetQLParameter(epsilon, lf, df, GetEffectiveCycleTime(runData),
                     currentTime, static_cast<float>(delta), epsilon_min);
      delta = 0.0;

      at = ChooseAction(S, st, epsilon);
      if (at >= 0 && at < (int)S[st].Ai.size()) {
        iCurr = S[st].Ai[at];
        kMax = (int)S[iCurr].par[0];
        betaMin = S[iCurr].par[1];
      }
    }

    // VNS Loop: current neighborhood
    VnsStepState step{
        .k = 1,
        .iter = Iter,
        .iter_melhora = IterMelhora,
        .iter_improv = 0,
        .delta = delta,
        .method = method,
    };
    int cycleImprov = 0;
    bool stopped = false;
    while (step.k <= kMax && currentTime < GetEffectiveCycleTime(runData)) {
      if (SOLVER_SHOULD_STOP) {
        stopped = true;
        break;
      }

      step.iter++;
      step.iter_improv = 0;

      // s' <- perturb the best solution in the neighborhood k (Alg. 22 line 5)
      beta = randomico(std::min(1.0, step.k * betaMin),
                       std::min(1.0, (step.k + 1) * betaMin));
      sLine = s;
      ShakeSolution(sLine, beta, beta, solver.getProblemDimension());
      solver.decodeSolution(sLine);

      // s*' <- local search (s')
      sBestLine = sLine;
      RVND(sBestLine, solver, runData.strategy, RKorder);

      // s <- acceptance criterion (s,s*', historico)
      AcceptNeighborhoodSolution(s, sBest, sBestLine, step, runData);

      currentTime = static_cast<float>(get_time_in_seconds() - start_timeMH);
      if (const double deltaT_NM = currentTime - lastNM_time;
          (step.iter_improv && deltaT_NM >= tauMinNM_sec) ||
          (deltaT_NM >= tauMaxNM_sec)) {
        const double prevOfv = s.ofv;
        NelderMeadSearch(s, solver);
        currentTime = static_cast<float>(get_time_in_seconds() - start_timeMH);
        lastNM_time = currentTime;

        if (s.ofv < prevOfv) {
          step.k = 1;
        }

        if (s.ofv < sBest.ofv) {
          step.delta = std::max(step.delta, ComputeDelta(sBest.ofv, s.ofv));
          sBest = s;
          step.iter_melhora = step.iter;
          step.iter_improv = 1;

          if (runData.debug > 0) {
            std::cout
                << "[DEBUG][MH] VNS (LS) encontrou nova melhor solucao na iteracao "
                << step.iter << ": ofv=" << sBest.ofv << std::endl;
          }

          UpdatePoolSolutions(sBest, method, runData.debug,
                              runData.poolUpdateMethod);
        }
      }

      if (step.iter_improv) {
        cycleImprov = 1;
      }

      currentTime = static_cast<float>(get_time_in_seconds() - start_timeMH);
    }
    Iter = step.iter;
    IterMelhora = step.iter_melhora;
    delta = step.delta;
    if (stopped) {
      break;
    }

    // Q-Learning Reward Phase (Post-Action)
    if (runData.control == 1 && !S.empty()) {
      R = cycleImprov ? 1.0 : 0.0;
      UpdateQValue(S, st, at, R, lf, df);
    }
  }

  if (runData.control == 1 && runData.qtableSave == 1 && !S.empty()) {
    SaveQTable(S, st, method);
  }

  if (runData.debug > 0) {
    std::cout << "[DEBUG][MH] VNS finalizado. Iteracoes=" << Iter
              << ", Melhor OFV=" << sBest.ofv << std::endl;
  }
}

} // namespace rkolib::mh