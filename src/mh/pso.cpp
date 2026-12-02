#include "rkolib/mh/pso.hpp"

#include "rkolib/core/method.hpp"
#include "rkolib/core/qlearning.hpp"
#include "rkolib/core/solver.hpp"

namespace rkolib::mh {

using namespace rkolib::core;

// -------------------------------------------------------------------------
// Helper Function: UpdateParticleVelocityAndPosition
// -------------------------------------------------------------------------
static void UpdateParticleVelocityAndPosition(TSol &x, const TSol &pBest,
                                              const TSol &gBest,
                                              std::vector<float> &v, float c1,
                                              float c2, float w, int dim) {
  for (int j = 0; j < dim; j++) {
    float r1 = (float)randomico(0, 1);
    float r2 = (float)randomico(0, 1);

    v[j] = w * (v[j] +
                (c1 * r1 * ((float)pBest.rk[j] - (float)x.rk[j])) +
                (c2 * r2 * ((float)gBest.rk[j] - (float)x.rk[j])));

    double oldrk = x.rk[j];
    x.rk[j] = x.rk[j] + v[j];

    if (x.rk[j] < 0.0 || x.rk[j] >= 1.0) {
      x.rk[j] = oldrk;
      v[j] = 0;
    }
  }
}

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
  double best_of_current = INFINITY;
  int best_generation = 0;
  int num_generations = 0;
  double delta = 0.0;
};

// -------------------------------------------------------------------------
// Helper Function: UpdateParticleSize
// Description: Internal logic to resize population based on Q-Learning
// -------------------------------------------------------------------------
static void UpdateParticleSize(PsoSwarm &swarm, const PsoParams &params,
                               RkoSolver &solver) {
  const int oldPsize = static_cast<int>(swarm.x.size());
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
      swarm.v[i][j] = static_cast<float>(randomico(0, 1));
    }

    UpdateParticleVelocityAndPosition(swarm.x[i], swarm.p_best[i], swarm.g_best,
                                      swarm.v[i], params.c1, params.c2,
                                      params.w, dim);
    solver.decodeSolution(swarm.x[i]);
    swarm.p_best[i] = swarm.x[i];
  }
}

// -------------------------------------------------------------------------
// Helper Function: EvolveParticles
// -------------------------------------------------------------------------
[[nodiscard]] static bool EvolveParticles(PsoSwarm &swarm,
                                          const PsoParams &params,
                                          RkoSolver &solver,
                                          const TRunData &runData) {
  const int currentPsize = static_cast<int>(swarm.x.size());
  bool improved = false;
  const int dim = solver.getProblemDimension();

  for (int i = 0; i < currentPsize; i++) {
    if (SOLVER_SHOULD_STOP) {
      if (runData.debug > 0) {
        std::cout << "[DEBUG][MH] PSO interrompido via SOLVER_SHOULD_STOP."
                  << std::endl;
      }
      return improved;
    }

    UpdateParticleVelocityAndPosition(swarm.x[i], swarm.p_best[i], swarm.g_best,
                                      swarm.v[i], params.c1, params.c2,
                                      params.w, dim);
    solver.decodeSolution(swarm.x[i]);

    if (swarm.x[i].ofv < swarm.best_of_current) {
      swarm.best_of_current = swarm.x[i].ofv;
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
  return improved;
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

  TSol Gbest;               // global best solution
  double bestOFcurrent = 0; // best ofv found in the current generation

  int numGenerations = 0; // number of generations
  float currentTime = 0;  // computational time of the search process
  int bestGeneration = 0; // number of generation that found the best solution
  int improv = 0;         // improvement flag

  double start_timeMH = get_time_in_seconds(); // start computational time
  double end_timeMH = get_time_in_seconds();   // end computational time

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

  const double math_eps = 1e-9;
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
    LoadQTable(S, method);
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
      V[i][j] = (float)randomico(0, 1);
    }

    if (X[i].ofv < Gbest.ofv) {
      Gbest = X[i];
    }
    Pbest[i] = X[i];
  }

  double lastNM_time = 0.0;
  const double tauMinNM_sec = static_cast<double>(runData.tauMinNM) * runData.MAXTIME;
  const double tauMaxNM_sec = static_cast<double>(runData.tauMaxNM) * runData.MAXTIME;

  PsoSwarm swarm{
      .x = std::move(X),
      .p_best = std::move(Pbest),
      .v = std::move(V),
      .g_best = Gbest,
      .best_of_current = INFINITY,
      .best_generation = bestGeneration,
      .num_generations = numGenerations,
      .delta = delta,
  };
  PsoParams params{.p_size = Psize, .c1 = c1, .c2 = c2, .w = w};

  // run the evolutionary process until stop criterion
  while (currentTime < runData.MAXTIME * runData.restart) {
    swarm.num_generations++;
    improv = 0;

    // -----------------------------------------------------------------
    // Q-Learning Update Phase (Pre-Action)
    // -----------------------------------------------------------------
    if (runData.control == 1 && !S.empty()) {
      SetQLParameter(epsilon, lf, df,
                     static_cast<int>(runData.MAXTIME * runData.restart),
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
    swarm.best_of_current = INFINITY;

    if (EvolveParticles(swarm, params, solver, runData)) {
      improv = 1;
      UpdatePoolSolutions(swarm.g_best, method, runData.debug,
                          runData.poolUpdateMethod);
    }

    if (SOLVER_SHOULD_STOP) {
      break;
    }

    currentTime = static_cast<float>(get_time_in_seconds() - start_timeMH);
    const double deltaT_NM = currentTime - lastNM_time;
    if ((improv && deltaT_NM >= tauMinNM_sec) || (deltaT_NM >= tauMaxNM_sec)) {
      TSol sNM = swarm.g_best;
      NelderMeadSearch(sNM, solver);
      currentTime = static_cast<float>(get_time_in_seconds() - start_timeMH);
      lastNM_time = currentTime;

      if (sNM.ofv < swarm.g_best.ofv) {
        swarm.delta =
            std::max(swarm.delta, ComputeDelta(swarm.g_best.ofv, sNM.ofv));
        swarm.g_best = sNM;
        if (!swarm.p_best.empty()) {
          const int chosen =
              irandomico(0, static_cast<int>(swarm.p_best.size()) - 1);
          swarm.p_best[chosen] = swarm.g_best;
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

    // -----------------------------------------------------------------
    // Q-Learning Reward Phase (Post-Action)
    // -----------------------------------------------------------------
    if (runData.control == 1 && !S.empty()) {
      if (improv) {
        R = 1;
        improv = 0;
      } else {
        R = (std::abs(swarm.best_of_current) > 1e-9)
                ? (swarm.g_best.ofv - swarm.best_of_current) /
                      (std::abs(swarm.best_of_current) + 1e-9)
                : 0;
      }

      UpdateQValue(S, st, at, R, lf, df);
    }

    end_timeMH = get_time_in_seconds();
    currentTime = static_cast<float>(end_timeMH - start_timeMH);
  }

  if (runData.control == 1 && !S.empty()) {
    SaveQTable(S, st, method);
  }

  if (runData.debug > 0) {
    std::cout << "[DEBUG][MH] PSO finalizado. Geraçoes="
              << swarm.num_generations << ", Melhor OFV=" << swarm.g_best.ofv
              << std::endl;
  }
}

} // namespace rkolib::mh