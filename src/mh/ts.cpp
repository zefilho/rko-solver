#include "rkolib/mh/ts.hpp"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <numeric>
#include <ranges>
#include <vector>

#include "rkolib/core/method.hpp"
#include "rkolib/core/qlearning.hpp"
#include "rkolib/core/solver.hpp"
#include "rkolib/utils/io.hpp"

namespace rkolib::mh {

using namespace rkolib::core;

struct TTabuMove {
  int i;
  int j;
  int expiration;
};

struct TsNeighborhoodState {
  TSol best_viz;
  int best_i = -1;
  int best_j = -1;
  float neighborhood_size = 0.5f;
  int iteration = 0;
};

// -------------------------------------------------------------------------
// Helper Function: IsMoveTabu
// -------------------------------------------------------------------------
[[nodiscard]] static bool IsMoveTabu(const std::vector<TTabuMove> &tabuList,
                                     int i, int j, int iteration) {
  return std::ranges::any_of(tabuList, [i, j, iteration](const TTabuMove &t) {
    return ((t.i == i && t.j == j) || (t.i == j && t.j == i)) &&
           iteration < t.expiration;
  });
}

// -------------------------------------------------------------------------
// Helper Function: ExploreNeighborhoodTS
// -------------------------------------------------------------------------
[[nodiscard]] static bool
ExploreNeighborhoodTS(const TSol &s, const TSol &sBest,
                      TsNeighborhoodState &nb,
                      const std::vector<TTabuMove> &tabuList,
                      RkoSolver &solver, const TRunData &runData) {
  const int dim = solver.getProblemDimension();
  nb.best_viz.ofv = std::numeric_limits<double>::infinity();
  nb.best_i = -1;
  nb.best_j = -1;

  const auto maxSamples = static_cast<int>(
      static_cast<double>(dim) * dim * nb.neighborhood_size);
  for (int k = 0; k < maxSamples; k++) {
    if (SOLVER_SHOULD_STOP) {
      if (runData.debug > 0) {
        std::cout << "[DEBUG][MH] TS interrompido via SOLVER_SHOULD_STOP."
                  << std::endl;
      }
      return false;
    }

    TSol sViz = s;
    const int i = irandomico(0, dim - 1);
    int j = irandomico(0, dim - 1);
    while (i == j && dim > 1) {
      j = irandomico(0, dim - 1);
    }

    std::swap(sViz.rk[i], sViz.rk[j]);
    solver.decodeSolution(sViz);

    bool isTabu = IsMoveTabu(tabuList, i, j, nb.iteration);

    // Aspiration criterion
    if (sViz.ofv < sBest.ofv) {
      isTabu = false;
    }

    if (!isTabu && sViz.ofv < nb.best_viz.ofv) {
      nb.best_viz = sViz;
      nb.best_i = i;
      nb.best_j = j;
    }
  }
  return true;
}

// -------------------------------------------------------------------------
// Main Algorithm: TS
// -------------------------------------------------------------------------
void TS(const TRunData &runData, RkoSolver &solver) {
  const char *method = "TS";

  TSol s;
  TSol sBest;
  TSol sBestViz;

  float currentTime = 0.0f;
  const double start_timeMH = get_time_in_seconds();

  int dim = solver.getProblemDimension();
  std::vector<int> RKorder(dim);
  std::iota(RKorder.begin(), RKorder.end(), 0);

  // Tabu Search parameters
  int tabuTenure = 10;
  float neighborhoodSize = 0.5f;
  int maxNoImprovement = 100;
  int noImprovement = 0;
  float betaMin = 0.05f;
  float betaMax = 0.25f;

  std::vector<TTabuMove> tabuList;
  int iteration = 0;

  // Q-Learning parameters
  std::vector<TState> S;
  int numPar = 5;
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
      maxNoImprovement = static_cast<int>(parameters[0][0]);
    if (!parameters[1].empty())
      tabuTenure = static_cast<int>(parameters[1][0]);
    if (!parameters[2].empty())
      neighborhoodSize = static_cast<float>(parameters[2][0]);
    if (!parameters[3].empty())
      betaMin = static_cast<float>(parameters[3][0]);
    if (!parameters[4].empty())
      betaMax = static_cast<float>(parameters[4][0]);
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
      maxNoImprovement = static_cast<int>(S[iCurr].par[0]);
      tabuTenure = static_cast<int>(S[iCurr].par[1]);
      neighborhoodSize = static_cast<float>(S[iCurr].par[2]);
      betaMin = static_cast<float>(S[iCurr].par[3]);
      betaMax = static_cast<float>(S[iCurr].par[4]);
    }
  }

  if (runData.debug > 0) {
    std::cout << "[DEBUG][MH] TS iniciado. maxNoImp=" << maxNoImprovement
              << ", tabuTenure=" << tabuTenure
              << ", neighSize=" << neighborhoodSize << std::endl;
  }

  // Initial solution
  CreateInitialSolutions(s, dim);
  solver.decodeSolution(s);
  sBest = s;
  UpdatePoolSolutions(sBest, method, runData.debug, runData.poolUpdateMethod);

  double lastNM_time = 0.0;
  const double tauMinNM_sec =
      static_cast<double>(runData.tauMinNM) * runData.MAXTIME;
  const double tauMaxNM_sec =
      static_cast<double>(runData.tauMaxNM) * runData.MAXTIME;

  while (currentTime < GetEffectiveCycleTime(runData) &&
         !SOLVER_SHOULD_STOP) {
    iteration++;
    int improv = 0;

    // Q-Learning Pre-Action
    if (runData.control == 1 && !S.empty()) {
      SetQLParameter(epsilon, lf, df,
                     std::max(1, static_cast<int>(std::ceil(GetEffectiveCycleTime(runData)))),
                     currentTime, static_cast<float>(delta), epsilon_min);
      delta = 0.0;

      at = ChooseAction(S, st, epsilon);
      if (at >= 0 && at < static_cast<int>(S[st].Ai.size())) {
        iCurr = S[st].Ai[at];
        maxNoImprovement = static_cast<int>(S[iCurr].par[0]);
        tabuTenure = static_cast<int>(S[iCurr].par[1]);
        neighborhoodSize = static_cast<float>(S[iCurr].par[2]);
        betaMin = static_cast<float>(S[iCurr].par[3]);
        betaMax = static_cast<float>(S[iCurr].par[4]);
      }
    }

    // Generate neighborhood
    TsNeighborhoodState nb{
        .best_viz = sBestViz,
        .best_i = -1,
        .best_j = -1,
        .neighborhood_size = neighborhoodSize,
        .iteration = iteration,
    };
    if (!ExploreNeighborhoodTS(s, sBest, nb, tabuList, solver, runData)) {
      break;
    }
    sBestViz = nb.best_viz;

    // Apply best move
    if (nb.best_i != -1) {
      s = sBestViz;

      tabuList.emplace_back(TTabuMove{nb.best_i, nb.best_j,
                                      iteration + tabuTenure});
      std::erase_if(tabuList, [iteration](const TTabuMove &m) {
        return iteration >= m.expiration;
      });

      if (s.ofv < sBest.ofv) {
        delta = std::max(delta, ComputeDelta(sBest.ofv, s.ofv));
        sBest = s;
        noImprovement = 0;
        improv = 1;
        UpdatePoolSolutions(sBest, method, runData.debug,
                            runData.poolUpdateMethod);
      } else {
        noImprovement++;
      }
    }

    // Diversification
    if (noImprovement >= maxNoImprovement) {
      ShakeSolution(s, betaMin, betaMax, dim);
      solver.decodeSolution(s);
      noImprovement = 0;
    }

    // Local Search (RVND)
    RVND(s, solver, runData.strategy, RKorder);
    if (s.ofv < sBest.ofv) {
      delta = std::max(delta, ComputeDelta(sBest.ofv, s.ofv));
      sBest = s;
      improv = 1;
      UpdatePoolSolutions(sBest, method, runData.debug,
                          runData.poolUpdateMethod);
    }

    // Deterministic condition to call Nelder-Mead
    currentTime = static_cast<float>(get_time_in_seconds() - start_timeMH);
    if (const double deltaT_NM = currentTime - lastNM_time;
        (improv && deltaT_NM >= tauMinNM_sec) || (deltaT_NM >= tauMaxNM_sec)) {
      NelderMeadSearch(s, solver);
      currentTime = static_cast<float>(get_time_in_seconds() - start_timeMH);
      lastNM_time = currentTime;

      if (s.ofv < sBest.ofv) {
        delta = std::max(delta, ComputeDelta(sBest.ofv, s.ofv));
        sBest = s;
        improv = 1;
        if (runData.debug > 0) {
          std::cout << "[DEBUG][MH] TS (LS) encontrou nova melhor solucao: ofv="
                    << sBest.ofv << std::endl;
        }
        UpdatePoolSolutions(sBest, method, runData.debug,
                            runData.poolUpdateMethod);
      }
    }

    // Q-Learning Update
    if (runData.control == 1 && !S.empty()) {
      R = improv ? 1.0 : -0.01;
      UpdateQValue(S, st, at, R, lf, df);
    }

    currentTime = static_cast<float>(get_time_in_seconds() - start_timeMH);
  }

  if (runData.control == 1 && runData.qtableSave == 1 && !S.empty()) {
    SaveQTable(S, st, method);
  }

  if (runData.debug > 0) {
    std::cout << "[DEBUG][MH] TS finalizado. Iteracoes=" << iteration
              << ", Melhor OFV=" << sBest.ofv << std::endl;
  }
}

} // namespace rkolib::mh

