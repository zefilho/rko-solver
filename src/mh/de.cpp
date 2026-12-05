#include "rkolib/mh/de.hpp"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <numeric>
#include <vector>

#include "rkolib/core/method.hpp"
#include "rkolib/core/qlearning.hpp"
#include "rkolib/core/solver.hpp"
#include "rkolib/utils/io.hpp"

namespace rkolib::mh {

using namespace rkolib::core;

// -------------------------------------------------------------------------
// Helper Function: UpdatePopulationDE
// -------------------------------------------------------------------------
static void UpdatePopulationDE(int sizePop, std::vector<TSol> &Pop,
                               RkoSolver &solver) {
  const auto oldPsize = static_cast<int>(Pop.size());

  if (oldPsize > sizePop) {
    std::ranges::sort(Pop, sortByFitness);
    Pop.resize(sizePop);
  } else if (oldPsize < sizePop) {
    Pop.resize(sizePop);
    int dim = solver.getProblemDimension();
    for (int k = oldPsize; k < sizePop; k++) {
      CreateInitialSolutions(Pop[k], dim);
      solver.decodeSolution(Pop[k]);
    }
  }
}

// -------------------------------------------------------------------------
// Helper Function: GenerateTrialDE
// -------------------------------------------------------------------------
static TSol GenerateTrialDE(int targetIdx, int sizePop, double Cr, double F,
                            const std::vector<TSol> &Pop, const TSol &bestInd,
                            RkoSolver &solver) {
  int r1 = 0;
  int r2 = 0;
  int r3 = 0;
  do {
    r1 = irandomico(0, sizePop - 1);
  } while (r1 == targetIdx);
  do {
    r2 = irandomico(0, sizePop - 1);
  } while (r2 == targetIdx || r2 == r1);
  do {
    r3 = irandomico(0, sizePop - 1);
  } while (r3 == targetIdx || r3 == r1 || r3 == r2);

  int dim = solver.getProblemDimension();
  TSol trial;
  trial.rk.resize(dim);
  int jrand = irandomico(0, dim - 1);

  const bool useRand1 = (randomico(0.0, 1.0) < 0.5);
  for (int j = 0; j < dim; ++j) {
    if (randomico(0, 1) <= Cr || j == jrand) {
      const double v =
          useRand1
              ? (Pop[r1].rk[j] + (F * (Pop[r2].rk[j] - Pop[r3].rk[j])))
              : (Pop[targetIdx].rk[j] + F * (bestInd.rk[j] - Pop[r1].rk[j]) +
                 F * (Pop[r2].rk[j] - Pop[r3].rk[j]));
      trial.rk[j] = ReflectKey(v);
    } else {
      trial.rk[j] = Pop[targetIdx].rk[j];
    }
  }

  solver.decodeSolution(trial);
  return trial;
}

struct DeGenerationState {
  int size_pop = 200;
  double cr = 0.50;
  double f = 0.50;
  TSol best_ind;
  int best_generation = 0;
  int num_generations = 0;
  int improv = 0;
  double delta = 0.0;
  float current_time = 0.0f;
  std::string_view method = "DE";
};

[[nodiscard]] static double ComputePopulationStdDev(const std::vector<TSol> &Pop) {
  double sum = 0.0;
  int count = 0;
  for (const auto &sol : Pop) {
    if (std::isfinite(sol.ofv)) {
      sum += sol.ofv;
      ++count;
    }
  }
  if (count <= 1) {
    return 0.0;
  }
  const double mean = sum / static_cast<double>(count);
  double sq_sum = 0.0;
  for (const auto &sol : Pop) {
    if (std::isfinite(sol.ofv)) {
      const double diff = sol.ofv - mean;
      sq_sum += diff * diff;
    }
  }
  return std::sqrt(sq_sum / static_cast<double>(count));
}

// -------------------------------------------------------------------------
// Helper Function: EvolveGenerationDE
// -------------------------------------------------------------------------
[[nodiscard]] static bool
EvolveGenerationDE(const std::vector<TSol> &Pop, std::vector<TSol> &PopNew,
                   DeGenerationState &state, std::vector<int> &RKorder,
                   RkoSolver &solver, const TRunData &runData) {
  const double maxTimeRestart =
      std::max(1e-9, GetEffectiveCycleTime(runData));
  const double sigmaF = ComputePopulationStdDev(Pop);
  const double temp =
      sigmaF * std::max(0.0, 1.0 - static_cast<double>(state.current_time) /
                                       maxTimeRestart);

  TSol bestTrial;
  bestTrial.ofv = std::numeric_limits<double>::infinity();
  int bestTrialIdx = -1;

  for (int i = 0; i < state.size_pop; ++i) {
    if (SOLVER_SHOULD_STOP) {
      if (runData.debug > 0) {
        std::cout << "[DEBUG][MH] DE interrompido via SOLVER_SHOULD_STOP."
                  << std::endl;
      }
      return false;
    }

    TSol trial = GenerateTrialDE(i, state.size_pop, state.cr, state.f, Pop,
                                 state.best_ind, solver);

    if (trial.ofv < bestTrial.ofv) {
      bestTrial = trial;
      bestTrialIdx = i;
    }

    if (trial.ofv <= Pop[i].ofv) {
      PopNew[i] = trial;
    } else if (temp > 1e-12 &&
               randomico(0.0, 1.0) <
                   std::exp(-(trial.ofv - Pop[i].ofv) / temp)) {
      PopNew[i] = trial;
    } else {
      PopNew[i] = Pop[i];
    }

    if (PopNew[i].ofv < state.best_ind.ofv) {
      state.delta = std::max(state.delta,
                             ComputeDelta(state.best_ind.ofv, PopNew[i].ofv));
      state.best_ind = PopNew[i];
      state.best_generation = state.num_generations;
      state.improv = 1;
      if (runData.debug > 0) {
        std::cout
            << "[DEBUG][MH] DE encontrou novo melhor individuo na geracao "
            << state.num_generations << ": ofv=" << state.best_ind.ofv
            << std::endl;
      }
      UpdatePoolSolutions(state.best_ind, state.method, runData.debug,
                          runData.poolUpdateMethod);
    }
  }

  // Apply RVND once per generation on the best trial vector (Alg. 16 line 15)
  if (bestTrialIdx != -1 && !SOLVER_SHOULD_STOP) {
    RVND(bestTrial, solver, runData.strategy, RKorder);
    if (bestTrial.ofv <= PopNew[bestTrialIdx].ofv) {
      PopNew[bestTrialIdx] = bestTrial;
    }
    if (bestTrial.ofv < state.best_ind.ofv) {
      state.delta =
          std::max(state.delta, ComputeDelta(state.best_ind.ofv, bestTrial.ofv));
      state.best_ind = bestTrial;
      state.best_generation = state.num_generations;
      state.improv = 1;
      if (runData.debug > 0) {
        std::cout
            << "[DEBUG][MH] DE (RVND) encontrou novo melhor individuo na geracao "
            << state.num_generations << ": ofv=" << state.best_ind.ofv
            << std::endl;
      }
      UpdatePoolSolutions(state.best_ind, state.method, runData.debug,
                          runData.poolUpdateMethod);
    }
  }

  return true;
}

// -------------------------------------------------------------------------
// Main Algorithm: DE
// -------------------------------------------------------------------------
void DE(const TRunData &runData, RkoSolver &solver) {
  const char *method = "DE";
  int sizePop = 200;
  double Cr = 0.50;
  double F = 0.50;

  std::vector<TSol> Pop;
  std::vector<TSol> PopNew;
  TSol bestInd;

  int numGenerations = 0;
  float currentTime = 0.0f;
  int bestGeneration = 0;
  int improv = 0;

  const double start_timeMH = get_time_in_seconds();

  std::vector<int> RKorder(solver.getProblemDimension());
  std::iota(RKorder.begin(), RKorder.end(), 0);

  // Q-Learning parameters
  std::vector<TState> S;
  int numPar = 3;
  int numStates = 0;
  int iCurr = 0;
  double epsilon = 0.0;
  double lf = 0.0;
  double df = 0.0;
  double R = 0.0;
  double delta = 0.0;
  const double epsilon_min = 0.1;
  int st = 0;
  int at = 0;

  std::vector<std::vector<double>> parameters(numPar);
  readParametersYaml(method, runData.control, parameters, numPar);

  if (runData.control == 0) {
    if (!parameters[0].empty())
      sizePop = static_cast<int>(parameters[0][0]);
    if (!parameters[1].empty())
      Cr = parameters[1][0];
    if (!parameters[2].empty())
      F = parameters[2][0];
  } else if (runData.control == 1) {
    CreateStates(parameters, numStates, numPar, S);
    if (runData.qtableLoad == 1) {
      LoadQTable(S, method);
    }

    epsilon = 0.95;
    delta = 0.0;
    if (!S.empty()) {
      iCurr = irandomico(0, numStates - 1);
      st = iCurr;
      sizePop = static_cast<int>(S[iCurr].par[0]);
      Cr = S[iCurr].par[1];
      F = S[iCurr].par[2];
    }
  }

  sizePop = std::max(4, sizePop);

  if (runData.debug > 0) {
    std::cout << "[DEBUG][MH] DE iniciado. sizePop=" << sizePop
              << ", Cr=" << Cr << ", F=" << F << std::endl;
  }

  Pop.resize(sizePop);
  PopNew.resize(sizePop);
  bestInd.ofv = std::numeric_limits<double>::infinity();

  int dim = solver.getProblemDimension();
  for (int i = 0; i < sizePop; ++i) {
    CreateInitialSolutions(Pop[i], dim);
    solver.decodeSolution(Pop[i]);
    if (Pop[i].ofv < bestInd.ofv) {
      bestInd = Pop[i];
    }
  }

  double lastNM_time = 0.0;
  const double tauMinNM_sec =
      static_cast<double>(runData.tauMinNM) * runData.MAXTIME;
  const double tauMaxNM_sec =
      static_cast<double>(runData.tauMaxNM) * runData.MAXTIME;

  while (currentTime < GetEffectiveCycleTime(runData) &&
         !SOLVER_SHOULD_STOP) {
    numGenerations++;
    improv = 0;

    // Q-Learning Pre-Action
    if (runData.control == 1 && !S.empty()) {
      SetQLParameter(epsilon, lf, df,
                     GetEffectiveCycleTime(runData),
                     currentTime, static_cast<float>(delta), epsilon_min);
      delta = 0.0;

      at = ChooseAction(S, st, epsilon);
      if (at >= 0 && at < static_cast<int>(S[st].Ai.size())) {
        iCurr = S[st].Ai[at];
        sizePop = std::max(4, static_cast<int>(S[iCurr].par[0]));
        Cr = S[iCurr].par[1];
        F = S[iCurr].par[2];

        UpdatePopulationDE(sizePop, Pop, solver);
        PopNew.resize(sizePop);
      }
    }

    DeGenerationState gen_state{
        .size_pop = sizePop,
        .cr = Cr,
        .f = F,
        .best_ind = bestInd,
        .best_generation = bestGeneration,
        .num_generations = numGenerations,
        .improv = improv,
        .delta = delta,
        .current_time = currentTime,
        .method = method,
    };

    if (!EvolveGenerationDE(Pop, PopNew, gen_state, RKorder, solver, runData)) {
      break;
    }
    bestInd = gen_state.best_ind;
    bestGeneration = gen_state.best_generation;
    improv = gen_state.improv;
    delta = gen_state.delta;

    // Deterministic condition to call Nelder-Mead
    currentTime = static_cast<float>(get_time_in_seconds() - start_timeMH);
    if (const double deltaT_NM = currentTime - lastNM_time;
        (improv && deltaT_NM >= tauMinNM_sec) || (deltaT_NM >= tauMaxNM_sec)) {
      double bestOFV = bestInd.ofv;
      NelderMeadSearch(bestInd, solver);
      currentTime = static_cast<float>(get_time_in_seconds() - start_timeMH);
      lastNM_time = currentTime;

      if (bestInd.ofv < bestOFV) {
        delta = std::max(delta, ComputeDelta(bestOFV, bestInd.ofv));
        bestGeneration = numGenerations;
        improv = 1;
        if (!PopNew.empty()) {
          *std::ranges::max_element(PopNew, {}, &TSol::ofv) = bestInd;
        }
        if (runData.debug > 0) {
          std::cout << "[DEBUG][MH] DE (LS) encontrou novo melhor individuo: ofv="
                    << bestInd.ofv << std::endl;
        }
        UpdatePoolSolutions(bestInd, method, runData.debug,
                            runData.poolUpdateMethod);
      }
    }

    Pop = PopNew;

    // Q-Learning Reward Phase (Post-Action)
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
  PopNew.clear();

  if (runData.debug > 0) {
    std::cout << "[DEBUG][MH] DE finalizado. Geracoes=" << numGenerations
              << ", Melhor Geracao=" << bestGeneration
              << ", Melhor OFV=" << bestInd.ofv << std::endl;
  }
}

} // namespace rkolib::mh

