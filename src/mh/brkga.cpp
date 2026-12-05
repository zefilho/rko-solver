#include "rkolib/mh/brkga.hpp"

#include "rkolib/core/method.hpp"
#include "rkolib/core/qlearning.hpp"
#include "rkolib/core/solver.hpp"
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <ranges>

namespace rkolib::mh {

using namespace rkolib::core;

// =========================================================================
// HELPER FUNCTIONS (INTERNAL)
// =========================================================================

// -------------------------------------------------------------------------
// Method: PUX (Parametric Uniform Crossover)
// -------------------------------------------------------------------------
static TSol PUX(int eliteSize, int popSize, double rhoe,
                const std::vector<TSol> &Pop, const int n) {
  int betterIdx = irandomico(0, eliteSize - 1);
  int otherIdx = (randomico(0, 1) < 0.5 && eliteSize < popSize)
                     ? irandomico(eliteSize, popSize - 1)
                     : irandomico(0, popSize - 1);
  if (popSize > 1) {
    while (otherIdx == betterIdx) {
      otherIdx = irandomico(0, popSize - 1);
    }
  }

  if (Pop[betterIdx].ofv > Pop[otherIdx].ofv) {
    std::swap(betterIdx, otherIdx);
  }

  TSol s = Pop[betterIdx];

  for (int j = 0; j < n; j++) {
    if (randomico(0, 1) >= rhoe) {
      s.rk[j] = Pop[otherIdx].rk[j];
    }
  }

  return s;
}

// -------------------------------------------------------------------------
// Method: UpdatePopSize
// -------------------------------------------------------------------------
static void UpdatePopSize(int p, double pe, double rhoe,
                          std::vector<TSol> &Pop, std::vector<TSol> &PopInter,
                          RkoSolver &solver) {
  const auto oldPsize = static_cast<int>(Pop.size());
  if (oldPsize == p) {
    return;
  }

  if (oldPsize > p) {
    Pop.resize(p);
    PopInter.resize(p);
    return;
  }

  Pop.resize(p);
  PopInter.resize(p);
  const int oldElite =
      std::clamp(static_cast<int>(std::lround(oldPsize * pe)), 1,
                 std::max(1, oldPsize - 1));

  for (int k = oldPsize; k < p; k++) {
    if (SOLVER_SHOULD_STOP) {
      return;
    }

    Pop[k] = PUX(oldElite, oldPsize, rhoe, Pop, solver.getProblemDimension());
    solver.decodeSolution(Pop[k]);
  }

  std::ranges::sort(Pop, sortByFitness);
}

struct BrkgaCrossoverParams {
  int elite_count = 0;
  int crossover_limit = 0;
  int pop_size = 0;
  double rhoe = 0.0;
};

// -------------------------------------------------------------------------
// Helper: GenerateOffspring
// -------------------------------------------------------------------------
[[nodiscard]] static bool
GenerateOffspring(const BrkgaCrossoverParams &params,
                  std::vector<TSol> &PopInter, const std::vector<TSol> &Pop,
                  int &bestOffIdx, RkoSolver &solver, const TRunData &runData) {
  bestOffIdx = -1;
  double bestOffOfv = std::numeric_limits<double>::infinity();

  for (int i = params.elite_count; i < params.crossover_limit; i++) {
    if (SOLVER_SHOULD_STOP) {
      if (runData.debug > 0) {
        std::cout << "[DEBUG][MH] BRKGA interrompido via SOLVER_SHOULD_STOP."
                  << std::endl;
      }
      return false;
    }

    PopInter[i] = PUX(params.elite_count, params.pop_size, params.rhoe, Pop,
                      solver.getProblemDimension());
    solver.decodeSolution(PopInter[i]);

    if (PopInter[i].ofv < bestOffOfv) {
      bestOffOfv = PopInter[i].ofv;
      bestOffIdx = i;
    }
  }
  return true;
}

// -------------------------------------------------------------------------
// Helper: GenerateMutants
// -------------------------------------------------------------------------
static bool GenerateMutants(int crossoverLimit, int p, std::vector<TSol> &PopInter,
                            RkoSolver &solver, const TRunData &runData) {
  for (int i = crossoverLimit; i < p; i++) {
    if (SOLVER_SHOULD_STOP) {
      if (runData.debug > 0) {
        std::cout << "[DEBUG][MH] BRKGA interrompido via SOLVER_SHOULD_STOP." << std::endl;
      }
      return false;
    }

    CreateInitialSolutions(PopInter[i], solver.getProblemDimension());
    solver.decodeSolution(PopInter[i]);
  }
  return true;
}

// =========================================================================
// MAIN ALGORITHM IMPLEMENTATION
// =========================================================================

void BRKGA(const TRunData &runData, RkoSolver &solver) {
  const char *method = "BRKGA";
  int p = 0;       // size of population
  double pe = 0.0; // fraction of population to be the elite-set
  double pm = 0.0; // fraction of population to be replaced by mutants
  double rhoe = 0.0; // probability that offspring inherit an allele from elite parent

  std::vector<TSol> Pop;      // current population
  std::vector<TSol> PopInter; // intermediary population
  TSol bestInd;               // best individual found in past generation

  int numGenerations = 0; // number of generations
  float currentTime = 0;  // computational time of the search process
  int improv = 0;         // improvement flag

  const double start_timeMH = get_time_in_seconds(); // start computational time

  std::vector<int> RKorder(solver.getProblemDimension());
  std::iota(RKorder.begin(), RKorder.end(), 0);

  // ---------------------------------------------------------------------
  // Q-Learning parameters
  // ---------------------------------------------------------------------
  std::vector<TState> S; // finite state space
  int numPar = 0;        // number of parameters
  int numStates = 0;     // number of states
  int iCurr = 0;         // current (initial) state
  double epsilon = 0;    // greed choice possibility
  double lf = 0;         // learning factor
  double df = 0;         // discount factor
  double R = 0;          // reward

  double delta = 0.0;
  int st = 0;
  int at = 0;

  numPar = 4;
  std::vector<std::vector<double>> parameters;
  parameters.resize(numPar);

  readParametersYaml(method, runData.control, parameters, numPar);

  // offline control
  if (runData.control == 0) {
    if (!parameters[0].empty()) { p = (int)parameters[0][0]; }
    if (!parameters[1].empty()) { pe = parameters[1][0]; }
    if (!parameters[2].empty()) { pm = parameters[2][0]; }
    if (!parameters[3].empty()) { rhoe = parameters[3][0]; }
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
      p = (int)S[iCurr].par[0];
      pe = S[iCurr].par[1];
      pm = S[iCurr].par[2];
      rhoe = S[iCurr].par[3];
    }
  }

  if (runData.debug > 0) {
    std::cout << "[DEBUG][MH] BRKGA iniciado. PopSize=" << p << ", pe=" << pe 
              << ", pm=" << pm << ", rhoe=" << rhoe << std::endl;
  }

  Pop.clear();
  PopInter.clear();
  Pop.resize(p);
  PopInter.resize(p);

  for (int i = 0; i < p; i++) {
    CreateInitialSolutions(Pop[i], solver.getProblemDimension());
    solver.decodeSolution(Pop[i]);
    PopInter[i] = Pop[i];
  }

  std::ranges::sort(Pop, sortByFitness);
  bestInd = Pop[0];
  UpdatePoolSolutions(bestInd, method, runData.debug, runData.poolUpdateMethod);

  double lastNM_time = 0.0;
  const double tauMinNM_sec = static_cast<double>(runData.tauMinNM) * runData.MAXTIME;
  const double tauMaxNM_sec = static_cast<double>(runData.tauMaxNM) * runData.MAXTIME;

  // run the evolutionary process until stop criterion
  while (currentTime < GetEffectiveCycleTime(runData)) {
    numGenerations++;
    improv = 0;

    // -----------------------------------------------------------------
    // Q-Learning Update Phase (Pre-Action)
    // -----------------------------------------------------------------
    if (runData.control == 1 && !S.empty()) {
      SetQLParameter(epsilon, lf, df, GetEffectiveCycleTime(runData),
                     currentTime, static_cast<float>(delta), 0.1);
      delta = 0.0;
      at = ChooseAction(S, st, epsilon);

      if (at >= 0 && at < (int)S[st].Ai.size()) {
        iCurr = S[st].Ai[at];
        p = (int)S[iCurr].par[0];
        pe = S[iCurr].par[1];
        pm = S[iCurr].par[2];
        rhoe = S[iCurr].par[3];

        UpdatePopSize(p, pe, rhoe, Pop, PopInter, solver);
      }
    }

    if ((int)PopInter.size() != p) {
      PopInter.resize(p);
    }

    // 1. ELITE
    const int eliteCount =
        std::clamp(static_cast<int>(std::lround(p * pe)), 1, p - 1);
    for (int i = 0; i < eliteCount; i++) {
      PopInter[i] = Pop[i];
    }

    // 2. CROSSOVER
    const int mutantCount =
        std::clamp(static_cast<int>(std::lround(p * pm)), 0, p - eliteCount);
    const int crossoverLimit = p - mutantCount;

    int bestOffIdx = -1;

    if (const BrkgaCrossoverParams cross_params{
            .elite_count = eliteCount,
            .crossover_limit = crossoverLimit,
            .pop_size = p,
            .rhoe = rhoe,
        };
        !GenerateOffspring(cross_params, PopInter, Pop, bestOffIdx, solver,
                           runData) ||
        !GenerateMutants(crossoverLimit, p, PopInter, solver, runData)) {
      break;
    }

    // Intensify best offspring via RVND (Doc v3 Algorithm 13 line 11)
    if (bestOffIdx != -1 && !SOLVER_SHOULD_STOP) {
      RVND(PopInter[bestOffIdx], solver, runData.strategy, RKorder);
    }

    Pop = PopInter;

    std::ranges::sort(Pop, sortByFitness);

    if (Pop[0].ofv < bestInd.ofv) {
      improv = 1;
      delta = std::max(delta, ComputeDelta(bestInd.ofv, Pop[0].ofv));
      bestInd = Pop[0];

      if (runData.debug > 0) {
        std::cout << "[DEBUG][MH] BRKGA encontrou novo melhor individuo na geracao "
                  << numGenerations << ": ofv=" << bestInd.ofv << std::endl;
      }

      UpdatePoolSolutions(Pop[0], method, runData.debug, runData.poolUpdateMethod);
    }

    currentTime = static_cast<float>(get_time_in_seconds() - start_timeMH);
    if (const double deltaT_NM = currentTime - lastNM_time;
        (improv && deltaT_NM >= tauMinNM_sec) || (deltaT_NM >= tauMaxNM_sec)) {
      NelderMeadSearch(Pop[0], solver);
      currentTime = static_cast<float>(get_time_in_seconds() - start_timeMH);
      lastNM_time = currentTime;

      if (Pop[0].ofv < bestInd.ofv) {
        improv = 1;
        delta = std::max(delta, ComputeDelta(bestInd.ofv, Pop[0].ofv));
        bestInd = Pop[0];

        if (runData.debug > 0) {
          std::cout << "[DEBUG][MH] BRKGA (LS) encontrou novo melhor individuo na geracao "
                    << numGenerations << ": ofv=" << bestInd.ofv << std::endl;
        }

        UpdatePoolSolutions(Pop[0], method, runData.debug, runData.poolUpdateMethod);
      }
    }

    // -----------------------------------------------------------------
    // Q-Learning Reward Phase (Post-Action)
    // -----------------------------------------------------------------
    if (runData.control == 1 && !S.empty()) {
      R = improv ? 1.0 : 0.0;
      UpdateQValue(S, st, at, R, lf, df);
    }

    currentTime = static_cast<float>(get_time_in_seconds() - start_timeMH);
  }

  if (runData.control == 1 && runData.qtableSave == 1 && !S.empty()) {
    SaveQTable(S, st, method);
  }

  Pop.clear();
  PopInter.clear();

  if (runData.debug > 0) {
    std::cout << "[DEBUG][MH] BRKGA finalizado. Geraçoes=" << numGenerations
              << ", Melhor OFV=" << bestInd.ofv << std::endl;
  }
}

} // namespace rkolib::mh