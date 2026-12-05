#include "rkolib/mh/pso.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <optional>
#include <ranges>

#include "rkolib/core/method.hpp"
#include "rkolib/core/qlearning.hpp"
#include "rkolib/core/solver.hpp"

namespace rkolib::mh {

using namespace rkolib::core;

struct PsoParams {
  int p_size = 0;
  float c1 = 0.0f;
  float c2 = 0.0f;
  float w = 0.0f;
};

struct PsoSwarm {
  std::vector<TSol> x;
  std::vector<TSol> p_best;
  std::vector<std::vector<float>> v;
  TSol g_best;
  int best_generation = 0;
  int num_generations = 0;
  double delta = 0.0;
};

// -------------------------------------------------------------------------
// Helper Function: UpdateParticleVelocityAndPosition
// -------------------------------------------------------------------------
static void UpdateParticleVelocityAndPosition(TSol &x, const TSol &pBest,
                                              const TSol &gBest,
                                              std::vector<float> &v,
                                              const PsoParams &params,
                                              int dim) {
  for (int j = 0; j < dim; j++) {
    const auto r1 = static_cast<float>(randomico(0, 1));
    const auto r2 = static_cast<float>(randomico(0, 1));

    v[j] = params.w *
           (v[j] +
            (params.c1 * r1 *
             (static_cast<float>(pBest.rk[j]) - static_cast<float>(x.rk[j]))) +
            (params.c2 * r2 *
             (static_cast<float>(gBest.rk[j]) - static_cast<float>(x.rk[j]))));

    double nextRk = x.rk[j] + static_cast<double>(v[j]);

    if (nextRk < 0.0 || nextRk >= 1.0) {
      nextRk = ReflectKey(nextRk);
      v[j] = -v[j];
    }
    x.rk[j] = nextRk;
  }
}

// -------------------------------------------------------------------------
// Helper Function: UpdateParticleSize
// Description: Internal logic to resize population based on Q-Learning
// -------------------------------------------------------------------------
static void UpdateParticleSize(PsoSwarm &swarm, const PsoParams &params,
                               RkoSolver &solver) {
  const auto oldPsize = static_cast<int>(swarm.x.size());
  if (oldPsize == params.p_size) {
    return;
  }

  if (oldPsize > params.p_size) {
    swarm.x.resize(params.p_size);
    swarm.p_best.resize(params.p_size);
    swarm.v.resize(params.p_size);
    return;
  }

  const int dim = solver.getProblemDimension();
  swarm.x.resize(params.p_size);
  swarm.p_best.resize(params.p_size);
  swarm.v.resize(params.p_size, std::vector<float>(dim));

  for (int i = oldPsize; i < params.p_size; i++) {
    CreateInitialSolutions(swarm.x[i], dim);
    swarm.p_best[i] = swarm.x[i];

    for (int j = 0; j < dim; j++) {
      swarm.v[i][j] = static_cast<float>(randomico(-0.1, 0.1));
    }

    UpdateParticleVelocityAndPosition(swarm.x[i], swarm.p_best[i], swarm.g_best,
                                      swarm.v[i], params, dim);
    solver.decodeSolution(swarm.x[i]);
    swarm.p_best[i] = swarm.x[i];
  }
}

// -------------------------------------------------------------------------
// Helper Function: EvolveParticles
// -------------------------------------------------------------------------
[[nodiscard]] static bool EvolveParticles(PsoSwarm &swarm,
                                          const PsoParams &params,
                                          std::vector<int> &RKorder,
                                          RkoSolver &solver,
                                          const TRunData &runData) {
  const auto currentPsize = static_cast<int>(swarm.x.size());
  bool improved = false;
  const int dim = solver.getProblemDimension();

  // Pre-select ring-topology local guides before mutating p_best (Alg. 17 line 6)
  std::vector<int> localGuideIdx(currentPsize);
  for (int i = 0; i < currentPsize; ++i) {
    const int prev = (i - 1 + currentPsize) % currentPsize;
    const int next = (i + 1) % currentPsize;
    int bestNeighbor = i;
    if (swarm.p_best[prev].ofv < swarm.p_best[bestNeighbor].ofv) {
      bestNeighbor = prev;
    }
    if (swarm.p_best[next].ofv < swarm.p_best[bestNeighbor].ofv) {
      bestNeighbor = next;
    }
    localGuideIdx[i] = bestNeighbor;
  }

  int bestParticleIdx = -1;
  double bestParticleOfv = std::numeric_limits<double>::infinity();

  for (int i = 0; i < currentPsize; i++) {
    if (SOLVER_SHOULD_STOP) {
      if (runData.debug > 0) {
        std::cout << "[DEBUG][MH] PSO interrompido via SOLVER_SHOULD_STOP."
                  << std::endl;
      }
      return improved;
    }

    const TSol localGuide = swarm.p_best[localGuideIdx[i]];
    UpdateParticleVelocityAndPosition(swarm.x[i], swarm.p_best[i], localGuide,
                                      swarm.v[i], params, dim);
    solver.decodeSolution(swarm.x[i]);

    if (swarm.x[i].ofv < bestParticleOfv) {
      bestParticleOfv = swarm.x[i].ofv;
      bestParticleIdx = i;
    }

    if (swarm.x[i].ofv < swarm.p_best[i].ofv) {
      swarm.p_best[i] = swarm.x[i];
    }

    if (swarm.x[i].ofv < swarm.g_best.ofv) {
      swarm.delta =
          std::max(swarm.delta, ComputeDelta(swarm.g_best.ofv, swarm.x[i].ofv));
      swarm.g_best = swarm.x[i];
      swarm.best_generation = swarm.num_generations;
      improved = true;

      if (runData.debug > 0) {
        std::cout << "[DEBUG][MH] PSO encontrou novo Gbest na geracao "
                  << swarm.num_generations << ": ofv=" << swarm.g_best.ofv
                  << std::endl;
      }
    }
  }

  // RVND on best particle of the generation (Doc v3 Algorithm 17 line 11)
  if (bestParticleIdx != -1 && !SOLVER_SHOULD_STOP) {
    RVND(swarm.x[bestParticleIdx], solver, runData.strategy, RKorder);
    if (swarm.x[bestParticleIdx].ofv < swarm.p_best[bestParticleIdx].ofv) {
      swarm.p_best[bestParticleIdx] = swarm.x[bestParticleIdx];
    }
    if (swarm.x[bestParticleIdx].ofv < swarm.g_best.ofv) {
      swarm.delta = std::max(
          swarm.delta,
          ComputeDelta(swarm.g_best.ofv, swarm.x[bestParticleIdx].ofv));
      swarm.g_best = swarm.x[bestParticleIdx];
      swarm.best_generation = swarm.num_generations;
      improved = true;
    }
  }

  return improved;
}

static void RestartStagnantParticles(PsoSwarm &swarm, RkoSolver &solver) {
  const auto p_size = static_cast<int>(swarm.x.size());
  if (p_size <= 0) {
    return;
  }
  const int dim = solver.getProblemDimension();
  const int num_restart =
      std::max(1, static_cast<int>(std::lround(0.20 * p_size)));

  std::vector<int> indices(p_size);
  std::iota(indices.begin(), indices.end(), 0);
  std::ranges::shuffle(indices, SOLVER_RNG);

  for (int k = 0; k < num_restart; ++k) {
    if (SOLVER_SHOULD_STOP) {
      break;
    }
    const int idx = indices[k];
    bool loaded_from_pool = false;
    if (randomico(0.0, 1.0) < 0.5) {
      std::optional<TSol> elite;
#pragma omp critical(pool_lock)
      {
        if (!SOLVER_POOL.empty()) {
          const int pool_idx =
              irandomico(0, static_cast<int>(SOLVER_POOL.size()) - 1);
          elite = SOLVER_POOL[pool_idx];
        }
      }
      if (elite.has_value()) {
        swarm.x[idx] = *elite;
        loaded_from_pool = true;
      }
    }
    if (!loaded_from_pool) {
      CreateInitialSolutions(swarm.x[idx], dim);
      solver.decodeSolution(swarm.x[idx]);
    }
    for (int j = 0; j < dim; ++j) {
      swarm.v[idx][j] = static_cast<float>(randomico(-0.1, 0.1));
    }
  }
}

// -------------------------------------------------------------------------
// Main Algorithm: PSO
// -------------------------------------------------------------------------
void PSO(const TRunData &runData, RkoSolver &solver) {
  const char *method = "PSO";
  int Psize = 0; // number of particles
  float c1 = 0.0;
  float c2 = 0.0;
  float w = 0.0;

  std::vector<TSol> X;               // current solutions
  std::vector<TSol> Pbest;           // best solutions
  std::vector<std::vector<float>> V; // particle velocity

  TSol Gbest; // global best solution

  int numGenerations = 0; // number of generations
  float currentTime = 0;  // computational time of the search process
  int bestGeneration = 0; // number of generation that found the best solution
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
    if (!parameters[0].empty()) { Psize = (int)parameters[0][0]; }
    if (!parameters[1].empty()) { c1 = (float)parameters[1][0]; }
    if (!parameters[2].empty()) { c2 = (float)parameters[2][0]; }
    if (!parameters[3].empty()) { w = (float)parameters[3][0]; }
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
      Psize = (int)S[iCurr].par[0];
      c1 = (float)S[iCurr].par[1];
      c2 = (float)S[iCurr].par[2];
      w = (float)S[iCurr].par[3];
    }
  }

  if (runData.debug > 0) {
    std::cout << "[DEBUG][MH] PSO iniciado. Psize=" << Psize << ", c1=" << c1 
              << ", c2=" << c2 << ", w=" << w << std::endl;
  }

  // initialize population
  X.clear();
  Pbest.clear();
  V.clear();

  X.resize(Psize);
  Pbest.resize(Psize);
  V.resize(Psize, std::vector<float>(solver.getProblemDimension()));

  Gbest.ofv = INFINITY;

  for (int i = 0; i < Psize; i++) {
    CreateInitialSolutions(X[i], solver.getProblemDimension());
    solver.decodeSolution(X[i]);

    for (int j = 0; j < solver.getProblemDimension(); j++) {
      V[i][j] = static_cast<float>(randomico(-0.1, 0.1));
    }

    if (X[i].ofv < Gbest.ofv) {
      Gbest = X[i];
    }
    Pbest[i] = X[i];
  }

  double lastNM_time = 0.0;
  const auto tauMinNM_sec = static_cast<double>(runData.tauMinNM) * runData.MAXTIME;
  const auto tauMaxNM_sec = static_cast<double>(runData.tauMaxNM) * runData.MAXTIME;

  PsoSwarm swarm{
      .x = std::move(X),
      .p_best = std::move(Pbest),
      .v = std::move(V),
      .g_best = Gbest,
      .best_generation = bestGeneration,
      .num_generations = numGenerations,
      .delta = delta,
  };
  PsoParams params{.p_size = Psize, .c1 = c1, .c2 = c2, .w = w};
  int noImp = 0;

  // run the evolutionary process until stop criterion
  while (currentTime < GetEffectiveCycleTime(runData)) {
    swarm.num_generations++;
    improv = 0;

    // -----------------------------------------------------------------
    // Q-Learning Update Phase (Pre-Action)
    // -----------------------------------------------------------------
    if (runData.control == 1 && !S.empty()) {
      SetQLParameter(epsilon, lf, df,
                     GetEffectiveCycleTime(runData),
                     currentTime, static_cast<float>(swarm.delta), 0.1);
      swarm.delta = 0.0;
      at = ChooseAction(S, st, epsilon);

      if (at >= 0 && at < static_cast<int>(S[st].Ai.size())) {
        iCurr = S[st].Ai[at];
        params.p_size = static_cast<int>(S[iCurr].par[0]);
        params.c1 = static_cast<float>(S[iCurr].par[1]);
        params.c2 = static_cast<float>(S[iCurr].par[2]);
        params.w = static_cast<float>(S[iCurr].par[3]);

        UpdateParticleSize(swarm, params, solver);
      }
    }

    // -----------------------------------------------------------------
    // PSO Evolution Phase
    // -----------------------------------------------------------------
    if (EvolveParticles(swarm, params, RKorder, solver, runData)) {
      improv = 1;
      UpdatePoolSolutions(swarm.g_best, method, runData.debug,
                          runData.poolUpdateMethod);
    }

    if (SOLVER_SHOULD_STOP) {
      break;
    }

    currentTime = static_cast<float>(get_time_in_seconds() - start_timeMH);
    if (const double deltaT_NM = currentTime - lastNM_time;
        (improv && deltaT_NM >= tauMinNM_sec) || (deltaT_NM >= tauMaxNM_sec)) {
      TSol sNM = swarm.g_best;
      NelderMeadSearch(sNM, solver);
      currentTime = static_cast<float>(get_time_in_seconds() - start_timeMH);
      lastNM_time = currentTime;

      if (sNM.ofv < swarm.g_best.ofv) {
        swarm.delta =
            std::max(swarm.delta, ComputeDelta(swarm.g_best.ofv, sNM.ofv));
        swarm.g_best = sNM;
        if (!swarm.p_best.empty()) {
          *std::ranges::max_element(swarm.p_best, {}, &TSol::ofv) =
              swarm.g_best;
        }
        swarm.best_generation = swarm.num_generations;
        improv = 1;

        if (runData.debug > 0) {
          std::cout << "[DEBUG][MH] PSO (LS) encontrou novo Gbest: ofv="
                    << swarm.g_best.ofv << std::endl;
        }

        UpdatePoolSolutions(swarm.g_best, method, runData.debug,
                            runData.poolUpdateMethod);
      }
    }

    // Anti-stagnation restart: 20% of particles after 20 gens (Alg. 17 lines 15-19)
    noImp = improv ? 0 : (noImp + 1);
    if (noImp >= 20 && !SOLVER_SHOULD_STOP) {
      RestartStagnantParticles(swarm, solver);
      noImp = 0;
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

  if (runData.debug > 0) {
    std::cout << "[DEBUG][MH] PSO finalizado. Geraçoes="
              << swarm.num_generations << ", Melhor OFV=" << swarm.g_best.ofv
              << std::endl;
  }
}

} // namespace rkolib::mh