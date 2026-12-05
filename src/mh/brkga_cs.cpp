#include "rkolib/mh/brkga_cs.hpp"

#include "rkolib/core/method.hpp"
#include "rkolib/core/qlearning.hpp"
#include "rkolib/core/solver.hpp"

namespace rkolib::mh {

using namespace rkolib::core;

// =========================================================================
// HELPER FUNCTIONS (INTERNAL)
// =========================================================================

// -------------------------------------------------------------------------
// Method: PearsonCorrelation
// -------------------------------------------------------------------------
static double PearsonCorrelation(const std::vector<double> &X,
                                 const std::vector<double> &Y, const int n) {
  double sumXY = 0;
  double sumX2 = 0;
  double sumY2 = 0;
  double sumX = 0;
  double sumY = 0;

  for (int j = 0; j < n; j++) {
    sumX += X[j];
    sumX2 += X[j] * X[j];
    sumXY += X[j] * Y[j];
    sumY += Y[j];
    sumY2 += Y[j] * Y[j];
  }

  double denominator =
      sqrt((n * sumX2 - sumX * sumX) * (n * sumY2 - sumY * sumY));

  if (denominator == 0) {
    return 0.0;
  }

  return ((n * sumXY) - (sumX * sumY)) / denominator;
}

// -------------------------------------------------------------------------
// Method: ParametricUniformCrossover
// -------------------------------------------------------------------------
static TSol ParametricUniformCrossover(int eliteSize, int popSize, double pm,
                                       double rhoe,
                                       const std::vector<TSol> &Pop,
                                       const int n) {
  int eliteParent = irandomico(0, eliteSize - 1);
  int nonEliteParent = irandomico(eliteSize, popSize - 1);

  TSol s = Pop[eliteParent];

  for (int j = 0; j < n; j++) {
    if (randomico(0, 1) < pm) {
      s.rk[j] = randomico(0, 1);
    } else {
      if (randomico(0, 1) < rhoe) {
        s.rk[j] = Pop[eliteParent].rk[j];
      } else {
        s.rk[j] = Pop[nonEliteParent].rk[j];
      }
    }
  }

  return s;
}

// -------------------------------------------------------------------------
// Method: ChaoticInd
// -------------------------------------------------------------------------
static void ChaoticInd(TSol &s, double rhoe, const int n) {
  for (int k = 0; k < n; k++) {
    if (randomico(0, 1) > rhoe) {
      s.rk[k] = randomico(0, 1);
    }
  }
}

// -------------------------------------------------------------------------
// Method: UpdatePopulationSize
// -------------------------------------------------------------------------
static void UpdatePopulationSize(int p, double pe, double pm, double rhoe,
                                 std::vector<TSol> &Pop,
                                 std::vector<TSol> &PopInter,
                                 RkoSolver &solver) {
  int oldPsize = (int)Pop.size();
  if (oldPsize == p) {
    return;
  }

  if (oldPsize > p) {
    PopInter = Pop;
    Pop.resize(p);

    for (int i = 0; i < (int)(p * pe); i++) {
      Pop[i] = PopInter[i];
    }

    int pos = (int)(pe * oldPsize);
    for (int i = (int)(p * pe); i < p; i++) {
      if (pos < (int)PopInter.size()) {
        Pop[i] = PopInter[pos++];
      } else {
        CreateInitialSolutions(Pop[i], solver.getProblemDimension());
        solver.decodeSolution(Pop[i]);
      }
    }

    PopInter.clear();
    PopInter.resize(p);
    return;
  }

  Pop.resize(p);

  const int oldElite =
      std::clamp(static_cast<int>(std::lround(oldPsize * pe)), 1,
                 std::max(1, oldPsize - 1));
  for (int k = oldPsize; k < p; k++) {
    if (SOLVER_SHOULD_STOP) {
      return;
    }

    Pop[k] = ParametricUniformCrossover(oldElite, oldPsize, pm, rhoe, Pop,
                                        solver.getProblemDimension());
    solver.decodeSolution(Pop[k]);
  }

  std::ranges::sort(Pop, sortByFitness);

  PopInter.clear();
  PopInter.resize(p);
}

// -------------------------------------------------------------------------
// Helper: GetBestNeighborLabel
// -------------------------------------------------------------------------
static int GetBestNeighborLabel(int currentLabel,
                                const std::map<int, double> &totalLabels) {
  if (totalLabels.empty()) {
    return currentLabel;
  }

  double melhorPeso = std::numeric_limits<double>::lowest();
  if (const auto it = totalLabels.find(currentLabel);
      it != totalLabels.end()) {
    melhorPeso = it->second;
  }

  int melhorLabel = currentLabel;
  for (const auto &pair : totalLabels) {
    if (pair.second > melhorPeso) {
      melhorLabel = pair.first;
      melhorPeso = pair.second;
    }
  }
  return melhorLabel;
}

// -------------------------------------------------------------------------
// Method: LP (Label Propagation)
// -------------------------------------------------------------------------
static void LP(const std::vector<std::vector<std::pair<int, double>>> &listaArestas,
               std::vector<int> &label) {
  int nk = (int)listaArestas.size();

  std::vector<int> ordemVisita(nk);
  std::iota(ordemVisita.begin(), ordemVisita.end(), 0);

  for (int i = 0; i < nk; i++) {
    label[i] = i;
  }

  int movimentos = 1;
  int pass = 0;

  while (movimentos && pass < 100) {
    ++pass;
    movimentos = 0;
    std::ranges::shuffle(ordemVisita, SOLVER_RNG);

    for (const int u : ordemVisita) {
      std::map<int, double> totalLabels;
      for (const auto &edge : listaArestas[u]) {
        const int labelVizinho = label[edge.first];
        totalLabels[labelVizinho] += edge.second;
      }

      const int melhorLabel = GetBestNeighborLabel(label[u], totalLabels);
      if (melhorLabel != label[u]) {
        label[u] = melhorLabel;
        movimentos = 1;
      }
    }
  }
}

// -------------------------------------------------------------------------
// Method: PromisingLP
// -------------------------------------------------------------------------
static void PromisingLP(int p, double pe, const std::vector<int> &label,
                        std::vector<int> &promising) {
  const int Tpe = std::clamp(static_cast<int>(std::lround(p * pe)), 1, p - 1);
  std::vector<int> seen_groups;

  for (int i = 0; i < Tpe; ++i) {
    if (std::ranges::find(seen_groups, label[i]) == seen_groups.end()) {
      seen_groups.emplace_back(label[i]);
      promising[i] = 1; // Pop[0..Tpe-1] is sorted: first occurrence is best
    }
  }
}

// -------------------------------------------------------------------------
// Method: IC (Initial Clustering)
// -------------------------------------------------------------------------
static void IC(int p, double pe, const std::vector<TSol> &Pop,
               std::vector<int> &promising, const int n) {
  const int Tpe = std::clamp(static_cast<int>(std::lround(p * pe)), 1, p - 1);
  std::vector<std::vector<std::pair<int, double>>> listaArestas(Tpe);
  double sigma = 0.6;

  for (int i = 0; i < Tpe - 1; i++) {
    for (int j = i + 1; j < Tpe; j++) {
      double pearson = PearsonCorrelation(Pop[i].rk, Pop[j].rk, n);
      if (pearson > sigma) {
        listaArestas[i].push_back(std::make_pair(j, pearson));
        listaArestas[j].push_back(std::make_pair(i, pearson));
      }
    }
  }

  std::vector<int> label(Tpe, 0);
  LP(listaArestas, label);
  PromisingLP(p, pe, label, promising);
}

struct BrkgaCsParams {
  int pop_size = 1597;
  double pe = 0.20;
  double pm = 0.03;
  double rhoe = 0.70;
};

struct BrkgaCsSearchState {
  TSol best_ind;
  int best_generation = 0;
  int num_generations = 0;
  int no_improv_brkga = 0;
  double delta = 0.0;
  std::string_view method = "BRKGA-CS";
};

// -------------------------------------------------------------------------
// Helper: CrossoverMating
// -------------------------------------------------------------------------
[[nodiscard]] static bool CrossoverMating(const BrkgaCsParams &params,
                                          std::vector<TSol> &PopInter,
                                          const std::vector<TSol> &Pop,
                                          RkoSolver &solver,
                                          const TRunData &runData) {
  const int eliteCount = std::clamp(
      static_cast<int>(std::lround(params.pop_size * params.pe)), 1,
      params.pop_size - 1);
  const int dim = solver.getProblemDimension();

  for (int i = eliteCount; i < params.pop_size; i++) {
    if (SOLVER_SHOULD_STOP) {
      if (runData.debug > 0) {
        std::cout << "[DEBUG][MH] BRKGA-CS interrompido via SOLVER_SHOULD_STOP."
                  << std::endl;
      }
      return false;
    }

    PopInter[i] = ParametricUniformCrossover(
        eliteCount, params.pop_size, params.pm, params.rhoe, Pop, dim);
    solver.decodeSolution(PopInter[i]);
  }
  return true;
}

// -------------------------------------------------------------------------
// Helper: ApplyCommunityLocalSearch
// -------------------------------------------------------------------------
[[nodiscard]] static bool
ApplyCommunityLocalSearch(std::vector<TSol> &Pop, const BrkgaCsParams &params,
                          BrkgaCsSearchState &state, std::vector<int> &RKorder,
                          RkoSolver &solver, const TRunData &runData) {
  state.no_improv_brkga = 0;
  const int limitElite = std::clamp(
      static_cast<int>(std::lround(params.pop_size * params.pe)), 1,
      params.pop_size - 1);
  std::vector promising(limitElite, 0);

  IC(params.pop_size, params.pe, Pop, promising, solver.getProblemDimension());

  std::vector<int> promisingSol;
  for (int i = 0; i < limitElite; i++) {
    if (SOLVER_SHOULD_STOP) {
      if (runData.debug > 0) {
        std::cout << "[DEBUG][MH] BRKGA-CS interrompido via SOLVER_SHOULD_STOP."
                  << std::endl;
      }
      return false;
    }

    if (promising[i] == 1) {
      promisingSol.emplace_back(i);
    } else {
      ChaoticInd(Pop[i], params.rhoe, solver.getProblemDimension());
      solver.decodeSolution(Pop[i]);
    }
  }

  for (unsigned int i = 0; i < promisingSol.size(); i++) {
    if (SOLVER_SHOULD_STOP) {
      if (runData.debug > 0) {
        std::cout << "[DEBUG][MH] BRKGA-CS interrompido via SOLVER_SHOULD_STOP."
                  << std::endl;
      }
      return false;
    }

    const int solIndex = promisingSol[i];
    if (i < 5) {
      RVND(Pop[solIndex], solver, runData.strategy, RKorder);
    }

    if (Pop[solIndex].ofv < state.best_ind.ofv) {
      state.delta =
          std::max(state.delta, ComputeDelta(state.best_ind.ofv, Pop[solIndex].ofv));
      state.best_ind = Pop[solIndex];
      state.best_generation = state.num_generations;
      state.no_improv_brkga = 0;

      if (runData.debug > 0) {
        std::cout
            << "[DEBUG][MH] BRKGA-CS (LS) encontrou nova melhor solucao: ofv="
            << state.best_ind.ofv << std::endl;
      }

      UpdatePoolSolutions(state.best_ind, state.method, runData.debug,
                          runData.poolUpdateMethod);
    }
  }

  std::ranges::sort(Pop, sortByFitness);
  return true;
}

// =========================================================================
// MAIN ALGORITHM IMPLEMENTATION
// =========================================================================

void BRKGA_CS(const TRunData &runData, RkoSolver &solver) {
  const char *method = "BRKGA-CS";
  int p = 1597;     // size of population
  double pe = 0.20; // fraction of population to be the elite-set
  double pm = 0.03; // fraction of population to be replaced by mutants
  double rhoe = 0.70; // probability that offspring inherit an allele from elite parent

  std::vector<TSol> Pop;      // current population
  std::vector<TSol> PopInter; // intermediary population
  TSol bestInd;               // best solution of the BRKGA-CS

  const double start_timeMH = get_time_in_seconds(); // start computational time

  int numGenerations = 0; // number of generations
  int bestGeneration = 0; // generation in which found the best solution
  float currentTime = 0;  // computational time of the search process
  int noImprovBRKGA = 0; // number of generations without improvement
  int improv = 0; // improvement flag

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
    std::cout << "[DEBUG][MH] BRKGA-CS iniciado. PopSize=" << p << ", pe=" << pe 
              << ", pm=" << pm << ", rhoe=" << rhoe << std::endl;
  }

  Pop.clear();
  PopInter.clear();
  Pop.resize(p);
  PopInter.resize(p);

  bestInd.ofv = std::numeric_limits<double>::infinity();

  for (int i = 0; i < p; i++) {
    CreateInitialSolutions(Pop[i], solver.getProblemDimension());
    solver.decodeSolution(Pop[i]);
    PopInter[i] = Pop[i];

    if (Pop[i].ofv < bestInd.ofv) {
      bestInd = Pop[i];
    }
  }

  std::ranges::sort(Pop, sortByFitness);

  double lastNM_time = 0.0;
  const auto tauMinNM_sec = static_cast<double>(runData.tauMinNM) * runData.MAXTIME;
  const auto tauMaxNM_sec = static_cast<double>(runData.tauMaxNM) * runData.MAXTIME;

  // run the evolutionary process until stop criterion
  while (currentTime < GetEffectiveCycleTime(runData) && !SOLVER_SHOULD_STOP) {
    numGenerations++;
    noImprovBRKGA++;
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

        UpdatePopulationSize(p, pe, pm, rhoe, Pop, PopInter, solver);
      }
    }

    if ((int)PopInter.size() != p) {
      PopInter.resize(p);
    }

    const int eliteLimit =
        std::clamp(static_cast<int>(std::lround(p * pe)), 1, p - 1);
    for (int i = 0; i < eliteLimit; i++) {
      PopInter[i] = Pop[i];
    }

    const BrkgaCsParams cs_params{
        .pop_size = p,
        .pe = pe,
        .pm = pm,
        .rhoe = rhoe,
    };
    if (!CrossoverMating(cs_params, PopInter, Pop, solver, runData)) {
      break;
    }

    Pop = PopInter;
    std::ranges::sort(Pop, sortByFitness);

    if (Pop[0].ofv < bestInd.ofv) {
      delta = std::max(delta, ComputeDelta(bestInd.ofv, Pop[0].ofv));
      bestInd = Pop[0];
      bestGeneration = numGenerations;
      noImprovBRKGA = 0;
      improv = 1;

      if (runData.debug > 0) {
        std::cout << "[DEBUG][MH] BRKGA-CS encontrou nova melhor solucao na geracao "
                  << numGenerations << ": ofv=" << bestInd.ofv << std::endl;
      }

      UpdatePoolSolutions(bestInd, method, runData.debug, runData.poolUpdateMethod);
    }

    currentTime = static_cast<float>(get_time_in_seconds() - start_timeMH);
    if (const double deltaT_NM = currentTime - lastNM_time;
        (improv && deltaT_NM >= tauMinNM_sec) || (deltaT_NM >= tauMaxNM_sec)) {
      NelderMeadSearch(Pop[0], solver);
      currentTime = static_cast<float>(get_time_in_seconds() - start_timeMH);
      lastNM_time = currentTime;

      if (Pop[0].ofv < bestInd.ofv) {
        delta = std::max(delta, ComputeDelta(bestInd.ofv, Pop[0].ofv));
        bestInd = Pop[0];
        bestGeneration = numGenerations;
        noImprovBRKGA = 0;
        improv = 1;

        if (runData.debug > 0) {
          std::cout << "[DEBUG][MH] BRKGA-CS (NM) encontrou nova melhor solucao na geracao "
                    << numGenerations << ": ofv=" << bestInd.ofv << std::endl;
        }

        UpdatePoolSolutions(bestInd, method, runData.debug, runData.poolUpdateMethod);
      }
    }

    // Local Search in Communities (Doc v3 Algorithm 14: before QLUpdate)
    if (noImprovBRKGA == 0 || noImprovBRKGA > 10) {
      BrkgaCsSearchState ls_state{
          .best_ind = bestInd,
          .best_generation = bestGeneration,
          .num_generations = numGenerations,
          .no_improv_brkga = noImprovBRKGA,
          .delta = delta,
          .method = method,
      };
      if (ApplyCommunityLocalSearch(Pop, cs_params, ls_state, RKorder, solver,
                                    runData)) {
        if (ls_state.best_ind.ofv < bestInd.ofv) {
          improv = 1;
        }
        bestInd = ls_state.best_ind;
        bestGeneration = ls_state.best_generation;
        noImprovBRKGA = ls_state.no_improv_brkga;
        delta = ls_state.delta;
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
    std::cout << "[DEBUG][MH] BRKGA-CS finalizado. Geraçoes=" << numGenerations
              << ", Melhor OFV=" << bestInd.ofv << std::endl;
  }
}

} // namespace rkolib::mh