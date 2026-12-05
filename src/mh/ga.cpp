#include "rkolib/mh/ga.hpp"

#include "rkolib/core/method.hpp"
#include "rkolib/core/qlearning.hpp"
#include "rkolib/core/solver.hpp"

namespace rkolib::mh {

using namespace rkolib::core;

// -------------------------------------------------------------------------
// Helper Function: UpdatePopulation (Internal)
// -------------------------------------------------------------------------
static void UpdatePopulation(int sizePop, std::vector<TSol> &Pop,
                             RkoSolver &solver) {
  const auto oldPsize = static_cast<int>(Pop.size());

  if (oldPsize > sizePop) {
    std::ranges::sort(Pop, sortByFitness);
    Pop.resize(sizePop);
  } else if (oldPsize < sizePop) {
    Pop.resize(sizePop);
    for (int k = oldPsize; k < sizePop; k++) {
      CreateInitialSolutions(Pop[k], solver.getProblemDimension());
      solver.decodeSolution(Pop[k]);
    }
  }
}

// -------------------------------------------------------------------------
// Helper Function: TournamentSelection
// -------------------------------------------------------------------------
static void TournamentSelection(const std::vector<TSol> &pop,
                                std::vector<TSol> &popInter, int sizePop) {
  for (int j = 0; j < sizePop; j++) {
    int p1 = 0;
    int p2 = 0;
    int p3 = 0;
    do {
      p1 = irandomico(0, sizePop - 1);
      p2 = irandomico(0, sizePop - 1);
      p3 = irandomico(0, sizePop - 1);
    } while (p1 == p2 || p1 == p3 || p2 == p3);

    int melhor = p1;
    if (pop[p2].ofv < pop[melhor].ofv) {
      melhor = p2;
    }
    if (pop[p3].ofv < pop[melhor].ofv) {
      melhor = p3;
    }
    popInter[j] = pop[melhor];
  }
}

// -------------------------------------------------------------------------
// Helper Function: CrossAndMutatePair
// -------------------------------------------------------------------------
static void CrossAndMutatePair(TSol &child1, TSol &child2,
                               const TSol &parent1, const TSol &parent2,
                               float probCros, float probMut,
                               RkoSolver &solver) {
  child1 = parent1;
  child2 = parent2;
  bool changed1 = false;
  bool changed2 = false;
  const int dim = solver.getProblemDimension();

  if (randomico(0.0, 1.0) < probCros) {
    for (int j = 0; j < dim; ++j) {
      if (randomico(0.0, 1.0) < 0.5) {
        std::swap(child1.rk[j], child2.rk[j]);
        changed1 = true;
        changed2 = true;
      }
    }
  }

  for (int j = 0; j < dim; ++j) {
    if (randomico(0.0, 1.0) < probMut) {
      child1.rk[j] = randomico(0.0, 1.0);
      changed1 = true;
    }
    if (randomico(0.0, 1.0) < probMut) {
      child2.rk[j] = randomico(0.0, 1.0);
      changed2 = true;
    }
  }

  if (changed1) {
    solver.decodeSolution(child1);
  }
  if (changed2) {
    solver.decodeSolution(child2);
  }
}

struct GaGenerationState {
  int size_pop = 0;
  float prob_cros = 0.0f;
  float prob_mut = 0.0f;
  TSol best_ind;
  int best_generation = 0;
  int num_generations = 0;
  int improv = 0;
  double delta = 0.0;
  std::string_view method = "GA";
};

// -------------------------------------------------------------------------
// Helper Function: EvaluateOffspring
// -------------------------------------------------------------------------
static void EvaluateOffspring(const TSol &child, GaGenerationState &state,
                              const TRunData &runData) {
  if (child.ofv < state.best_ind.ofv) {
    state.delta =
        std::max(state.delta, ComputeDelta(state.best_ind.ofv, child.ofv));
    state.best_ind = child;
    state.best_generation = state.num_generations;
    state.improv = 1;
    if (runData.debug > 0) {
      std::cout << "[DEBUG][MH] GA encontrou novo melhor individuo na geracao "
                << state.num_generations << ": ofv=" << state.best_ind.ofv
                << std::endl;
    }
    UpdatePoolSolutions(state.best_ind, state.method, runData.debug,
                        runData.poolUpdateMethod);
  }
}

// -------------------------------------------------------------------------
// Helper Function: ReproduceGeneration
// -------------------------------------------------------------------------
[[nodiscard]] static bool
ReproduceGeneration(std::vector<TSol> &PopNew,
                    const std::vector<TSol> &PopInter,
                    GaGenerationState &state, RkoSolver &solver,
                    const TRunData &runData) {
  for (int i = 0; i < state.size_pop - 1; i += 2) {
    if (SOLVER_SHOULD_STOP) {
      if (runData.debug > 0) {
        std::cout << "[DEBUG][MH] GA interrompido via SOLVER_SHOULD_STOP."
                  << std::endl;
      }
      return false;
    }

    CrossAndMutatePair(PopNew[i], PopNew[i + 1], PopInter[i], PopInter[i + 1],
                       state.prob_cros, state.prob_mut, solver);
    EvaluateOffspring(PopNew[i], state, runData);
    EvaluateOffspring(PopNew[i + 1], state, runData);
  }

  if (state.size_pop % 2 == 1 && !SOLVER_SHOULD_STOP) {
    const int last = state.size_pop - 1;
    PopNew[last] = PopInter[last];
    bool changed = false;
    const int dim = solver.getProblemDimension();
    for (int j = 0; j < dim; ++j) {
      if (randomico(0.0, 1.0) < state.prob_mut) {
        PopNew[last].rk[j] = randomico(0.0, 1.0);
        changed = true;
      }
    }
    if (changed) {
      solver.decodeSolution(PopNew[last]);
    }
    EvaluateOffspring(PopNew[last], state, runData);
  }
  return true;
}

// -------------------------------------------------------------------------
// Main Algorithm: GA
// -------------------------------------------------------------------------
void GA(const TRunData &runData, RkoSolver &solver) {
  const char *method = "GA";
  int sizePop = 0;      // population size
  float probCros = 0.0; // crossover probability
  float probMut = 0.0;  // mutation probability

  std::vector<TSol> Pop;      // current population
  std::vector<TSol> PopInter; // selected individuals to evolutionary process
  std::vector<TSol> PopNew;   // offsprings

  TSol bestInd; // best solution found in SGA

  int numGenerations = 0; // number of generations
  float currentTime = 0;  // computational time of the search process
  int bestGeneration = 0; // generation in which found the best solution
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

  numPar = 3;
  std::vector<std::vector<double>> parameters;
  parameters.resize(numPar);

  readParametersYaml(method, runData.control, parameters, numPar);

  // offline control
  if (runData.control == 0) {
    if (!parameters[0].empty()) { sizePop = (int)parameters[0][0]; }
    if (!parameters[1].empty()) { probCros = (float)parameters[1][0]; }
    if (!parameters[2].empty()) { probMut = (float)parameters[2][0]; }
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
      sizePop = (int)S[iCurr].par[0];
      probCros = (float)S[iCurr].par[1];
      probMut = (float)S[iCurr].par[2];
    }
  }

  if (runData.debug > 0) {
    std::cout << "[DEBUG][MH] GA iniciado. sizePop=" << sizePop << ", probCros=" << probCros 
              << ", probMut=" << probMut << std::endl;
  }

  // initialize population
  Pop.resize(sizePop);
  PopNew.resize(sizePop);
  PopInter.resize(sizePop);

  bestInd.ofv = std::numeric_limits<double>::infinity();

  for (int i = 0; i < sizePop; i++) {
    CreateInitialSolutions(Pop[i], solver.getProblemDimension());
    solver.decodeSolution(Pop[i]);

    if (Pop[i].ofv < bestInd.ofv) {
      bestInd = Pop[i];
    }
  }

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
        sizePop = (int)S[iCurr].par[0];
        probCros = (float)S[iCurr].par[1];
        probMut = (float)S[iCurr].par[2];

        UpdatePopulation(sizePop, Pop, solver);
      }
    }

    if ((int)PopNew.size() != sizePop) {
      PopNew.resize(sizePop);
    }
    if ((int)PopInter.size() != sizePop) {
      PopInter.resize(sizePop);
    }

    // -----------------------------------------------------------------
    // Selection (Tournament)
    // -----------------------------------------------------------------
    TournamentSelection(Pop, PopInter, sizePop);

    // -----------------------------------------------------------------
    // Crossover & Mutation
    // -----------------------------------------------------------------
    GaGenerationState gen_state{
        .size_pop = sizePop,
        .prob_cros = probCros,
        .prob_mut = probMut,
        .best_ind = bestInd,
        .best_generation = bestGeneration,
        .num_generations = numGenerations,
        .improv = improv,
        .delta = delta,
        .method = method,
    };

    if (!ReproduceGeneration(PopNew, PopInter, gen_state, solver, runData)) {
      break;
    }
    bestInd = gen_state.best_ind;
    bestGeneration = gen_state.best_generation;
    improv = gen_state.improv;
    delta = gen_state.delta;

    // RVND on best offspring of the generation (Doc v3 Algorithm 15 line 10)
    if (!PopNew.empty() && !SOLVER_SHOULD_STOP) {
      const auto bestOffIt = std::ranges::min_element(PopNew, {}, &TSol::ofv);
      RVND(*bestOffIt, solver, runData.strategy, RKorder);
      if (bestOffIt->ofv < bestInd.ofv) {
        delta = std::max(delta, ComputeDelta(bestInd.ofv, bestOffIt->ofv));
        bestInd = *bestOffIt;
        bestGeneration = numGenerations;
        improv = 1;
        UpdatePoolSolutions(bestInd, method, runData.debug,
                            runData.poolUpdateMethod);
      }
    }

    // Elitism: preserve best from previous generation (Algorithm 15 line 12)
    if (!Pop.empty() && !PopNew.empty()) {
      const auto bestPrevIt = std::ranges::min_element(Pop, {}, &TSol::ofv);
      const auto worstNewIt = std::ranges::max_element(PopNew, {}, &TSol::ofv);
      if (bestPrevIt->ofv < worstNewIt->ofv) {
        *worstNewIt = *bestPrevIt;
      }
    }

    // -----------------------------------------------------------------
    // Local Search (Nelder-Mead)
    // -----------------------------------------------------------------
    currentTime = static_cast<float>(get_time_in_seconds() - start_timeMH);
    if (const double deltaT_NM = currentTime - lastNM_time;
        (improv && deltaT_NM >= tauMinNM_sec) || (deltaT_NM >= tauMaxNM_sec)) {
      TSol sNM = bestInd;
      NelderMeadSearch(sNM, solver);
      currentTime = static_cast<float>(get_time_in_seconds() - start_timeMH);
      lastNM_time = currentTime;

      if (sNM.ofv < bestInd.ofv) {
        delta = std::max(delta, ComputeDelta(bestInd.ofv, sNM.ofv));
        bestInd = sNM;
        if (!PopNew.empty()) {
          *std::ranges::max_element(PopNew, {}, &TSol::ofv) = bestInd;
        }
        bestGeneration = numGenerations;
        improv = 1;
        if (runData.debug > 0) {
          std::cout << "[DEBUG][MH] GA (LS) encontrou novo melhor individuo: ofv=" << bestInd.ofv << std::endl;
        }
        UpdatePoolSolutions(bestInd, method, runData.debug, runData.poolUpdateMethod);
      }
    }

    // replace the population with offspring
    Pop = PopNew;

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
  PopNew.clear();
  PopInter.clear();

  if (runData.debug > 0) {
    std::cout << "[DEBUG][MH] GA finalizado. Geraçoes=" << numGenerations
              << ", Melhor OFV=" << bestInd.ofv << std::endl;
  }
}

} // namespace rkolib::mh