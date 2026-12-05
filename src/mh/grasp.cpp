#include "rkolib/mh/grasp.hpp"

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

// -------------------------------------------------------------------------
// Helper Function: LineSearch (Internal)
// -------------------------------------------------------------------------
static void LineSearch(TSol s, float h, int i, double &bestZ, double &bestF,
                       RkoSolver &solver) {
  bestZ = 0.0;
  bestF = std::numeric_limits<double>::infinity();

  std::vector<double> rk;
  rk.push_back(s.rk[i]);

  int maxTau = (h > 1e-9f) ? static_cast<int>(std::ceil(1.0 / h)) : 1;
  for (int tau = 1; tau <= maxTau; tau++) {
    double up = s.rk[i] + tau * h;
    double down = s.rk[i] - tau * h;

    if (up >= 0.0 && up < 1.0) {
      rk.push_back(up);
    }
    if (down >= 0.0 && down < 1.0) {
      rk.push_back(down);
    }
  }

  int q = 1;
  if (h > 1e-9f) {
    q = static_cast<int>(std::ceil(std::log2(1.0 / static_cast<double>(h)))) +
        1;
  }
  if (q > static_cast<int>(rk.size())) {
    q = static_cast<int>(rk.size());
  }

  std::ranges::shuffle(rk, SOLVER_RNG);

  for (int j = 0; j < q; j++) {
    if (SOLVER_SHOULD_STOP) {
      break;
    }

    s.rk[i] = rk[j];
    solver.decodeSolution(s);

    if (s.ofv < bestF) {
      bestZ = s.rk[i];
      bestF = s.ofv;
    }
  }
}

struct GraspRclBuffers {
  std::vector<double> z;
  std::vector<double> g;
  std::vector<int> rcl;

  explicit GraspRclBuffers(int n)
      : z(n), g(n, std::numeric_limits<double>::infinity()) {}
};

// -------------------------------------------------------------------------
// Helper Function: BuildGraspRcl (Internal)
// -------------------------------------------------------------------------
static void BuildGraspRcl(const TSol &s, float h, float alpha,
                          const std::vector<int> &chosenRK,
                          GraspRclBuffers &buf, RkoSolver &solver) {
  buf.rcl.clear();
  std::ranges::fill(buf.z, 0.0);
  std::ranges::fill(buf.g, std::numeric_limits<double>::infinity());

  double minG = std::numeric_limits<double>::infinity();
  double maxG = -std::numeric_limits<double>::infinity();

  for (const int i : chosenRK) {
    TSol sAux = s;
    LineSearch(sAux, h, i, buf.z[i], buf.g[i], solver);

    if (buf.g[i] < minG) {
      minG = buf.g[i];
    }
    if (buf.g[i] > maxG && buf.g[i] < std::numeric_limits<double>::infinity()) {
      maxG = buf.g[i];
    }
  }

  if (minG == std::numeric_limits<double>::infinity()) {
    return;
  }

  const double threshold = std::lerp(minG, maxG, static_cast<double>(alpha));
  for (const int i : chosenRK) {
    if (buf.g[i] <= threshold) {
      buf.rcl.push_back(i);
    }
  }
}

// -------------------------------------------------------------------------
// Helper Function: ConstrutiveGreedyRandomized (Internal)
// -------------------------------------------------------------------------
static void ConstrutiveGreedyRandomized(TSol &s, float h, float alpha,
                                        RkoSolver &solver) {
  int n = solver.getProblemDimension();
  std::vector<int> UnFixed(n);
  std::vector<int> chosenRK;
  GraspRclBuffers buf(n);

  double betaMin = 0.3;
  double betaMax = 0.7;
  double intensity = randomico(betaMin, betaMax);

  std::iota(UnFixed.begin(), UnFixed.end(), 0);
  std::ranges::shuffle(UnFixed, SOLVER_RNG);

  int numRebuild = std::min(n, static_cast<int>(std::ceil(n * intensity)));
  UnFixed.resize(numRebuild);

  for (int k = 0; k < numRebuild; k++) {
    s.rk[UnFixed[k]] = randomico(0.0, 0.999999);
  }
  solver.decodeSolution(s);

  while (!UnFixed.empty()) {
    if (SOLVER_SHOULD_STOP) {
      return;
    }

    auto kMax = static_cast<int>(UnFixed.size() * 0.1);
    if (kMax < 2) {
      kMax = 2;
    }
    if (kMax > static_cast<int>(UnFixed.size())) {
      kMax = static_cast<int>(UnFixed.size());
    }

    chosenRK = UnFixed;
    std::ranges::shuffle(chosenRK, SOLVER_RNG);
    chosenRK.resize(kMax);

    BuildGraspRcl(s, h, alpha, chosenRK, buf, solver);
    if (buf.rcl.empty()) {
      break;
    }

    const int kBest =
        buf.rcl[irandomico(0, static_cast<int>(buf.rcl.size()) - 1)];
    s.rk[kBest] = buf.z[kBest];
    s.ofv = buf.g[kBest];

    if (const auto it = std::ranges::find(UnFixed, kBest);
        it != UnFixed.end()) {
      UnFixed.erase(it);
    }
  }

  solver.decodeSolution(s);
}

struct GraspStepState {
  float h = 0.0f;
  float alpha_grasp = 0.1f;
  int iter = 0;
  int improv = 0;
  double delta = 0.0;
  double avg_delta = 0.0;
  float current_time = 0.0f;
  double start_time_mh = 0.0;
  double last_nm_time = 0.0;
  double tau_min_nm_sec = 0.0;
  double tau_max_nm_sec = 0.0;
  std::string_view method = "GRASP";
  std::vector<int> rk_order;
  TSol s_line_best;
};

// -------------------------------------------------------------------------
// Helper Function: GraspInnerStep
// -------------------------------------------------------------------------
[[nodiscard]] static bool GraspInnerStep(TSol &s, TSol &sBest,
                                         GraspStepState &step,
                                         RkoSolver &solver,
                                         const TRunData &runData) {
  if (SOLVER_SHOULD_STOP) {
    if (runData.debug > 0) {
      std::cout << "[DEBUG][MH] GRASP interrompido via SOLVER_SHOULD_STOP."
                << std::endl;
    }
    return false;
  }

  step.iter++;

  TSol sLine = s;
  const float effectiveAlpha =
      (runData.control == 0) ? static_cast<float>(randomico(0.1, 0.9))
                             : step.alpha_grasp;
  ConstrutiveGreedyRandomized(sLine, step.h, effectiveAlpha, solver);

  step.s_line_best = sLine;
  RVND(step.s_line_best, solver, runData.strategy, step.rk_order);

  if (step.s_line_best.ofv < sBest.ofv) {
    step.delta =
        std::max(step.delta, ComputeDelta(sBest.ofv, step.s_line_best.ofv));
    sBest = step.s_line_best;
    step.improv = 1;

    if (runData.debug > 0) {
      std::cout
          << "[DEBUG][MH] GRASP encontrou nova melhor solucao na iteracao "
          << step.iter << ": ofv=" << sBest.ofv << std::endl;
    }
    UpdatePoolSolutions(step.s_line_best, step.method, runData.debug,
                        runData.poolUpdateMethod);
  } else {
    step.h /= 2.0f;
  }

  if (step.s_line_best.ofv <= s.ofv) {
    s = step.s_line_best;
  } else {
    const double diff = step.s_line_best.ofv - s.ofv;
    step.avg_delta = (step.avg_delta == 0.0)
                         ? diff
                         : (0.9 * step.avg_delta + 0.1 * diff);
    const double T = std::max(
        0.0, 1.0 - step.current_time / GetEffectiveCycleTime(runData));
    const double denom = T * step.avg_delta;
    if (denom > 1e-12 && randomico(0.0, 1.0) < std::exp(-diff / denom)) {
      s = step.s_line_best;
    }
  }

  step.current_time =
      static_cast<float>(get_time_in_seconds() - step.start_time_mh);
  if (const double deltaT_NM = step.current_time - step.last_nm_time;
      (step.improv && deltaT_NM >= step.tau_min_nm_sec) ||
      (deltaT_NM >= step.tau_max_nm_sec)) {
    NelderMeadSearch(s, solver);
    step.current_time =
        static_cast<float>(get_time_in_seconds() - step.start_time_mh);
    step.last_nm_time = step.current_time;

    if (s.ofv < sBest.ofv) {
      step.delta = std::max(step.delta, ComputeDelta(sBest.ofv, s.ofv));
      sBest = s;
      step.improv = 1;

      if (runData.debug > 0) {
        std::cout
            << "[DEBUG][MH] GRASP (LS) encontrou nova melhor solucao na iteracao "
            << step.iter << ": ofv=" << sBest.ofv << std::endl;
      }
      UpdatePoolSolutions(sBest, step.method, runData.debug,
                          runData.poolUpdateMethod);
    }
  }

  step.current_time =
      static_cast<float>(get_time_in_seconds() - step.start_time_mh);
  return true;
}

// -------------------------------------------------------------------------
// Main Algorithm: GRASP
// -------------------------------------------------------------------------
void GRASP(const TRunData &runData, RkoSolver &solver) {
  const char *method = "GRASP";
  TSol s;
  TSol sLineBest;
  TSol sBest;

  float currentTime = 0.0f;

  const double start_timeMH = get_time_in_seconds();

  int dim = solver.getProblemDimension();
  std::vector<int> RKorder(dim);
  std::iota(RKorder.begin(), RKorder.end(), 0);

  float alphaGrasp = 0.1f;
  float hs = 0.125f;
  float he = 0.00098f;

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
      alphaGrasp = static_cast<float>(parameters[0][0]);
    if (!parameters[1].empty())
      hs = static_cast<float>(parameters[1][0]);
    if (!parameters[2].empty())
      he = static_cast<float>(parameters[2][0]);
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
      alphaGrasp = static_cast<float>(S[iCurr].par[0]);
      hs = static_cast<float>(S[iCurr].par[1]);
      he = static_cast<float>(S[iCurr].par[2]);
    }
  }

  if (runData.debug > 0) {
    std::cout << "[DEBUG][MH] GRASP iniciado. alphaGrasp=" << alphaGrasp
              << ", hs=" << hs << ", he=" << he << std::endl;
  }

  CreateInitialSolutions(s, dim);
  solver.decodeSolution(s);
  sBest = s;
  sLineBest = s;
  UpdatePoolSolutions(sBest, method, runData.debug, runData.poolUpdateMethod);

  GraspStepState step{
      .h = hs,
      .alpha_grasp = alphaGrasp,
      .iter = 0,
      .improv = 0,
      .delta = delta,
      .current_time = currentTime,
      .start_time_mh = start_timeMH,
      .last_nm_time = 0.0,
      .tau_min_nm_sec = static_cast<double>(runData.tauMinNM) * runData.MAXTIME,
      .tau_max_nm_sec = static_cast<double>(runData.tauMaxNM) * runData.MAXTIME,
      .method = method,
      .rk_order = std::move(RKorder),
      .s_line_best = s,
  };

  while (step.current_time < GetEffectiveCycleTime(runData) &&
         !SOLVER_SHOULD_STOP) {
    step.improv = 0;

    if (runData.control == 1 && !S.empty()) {
      SetQLParameter(epsilon, lf, df,
                     GetEffectiveCycleTime(runData),
                     step.current_time, static_cast<float>(step.delta),
                     epsilon_min);
      step.delta = 0.0;
      at = ChooseAction(S, st, epsilon);

      if (at >= 0 && at < static_cast<int>(S[st].Ai.size())) {
        iCurr = S[st].Ai[at];
        alphaGrasp = static_cast<float>(S[iCurr].par[0]);
        hs = static_cast<float>(S[iCurr].par[1]);
        he = static_cast<float>(S[iCurr].par[2]);
      }
    }

    if (hs < he) {
      std::swap(hs, he);
    }

    step.h = hs;
    step.alpha_grasp = alphaGrasp;
    bool stopped = false;
    while (step.h >= he && step.h > 1e-9f &&
           step.current_time < GetEffectiveCycleTime(runData) &&
           !SOLVER_SHOULD_STOP) {
      if (runData.control == 0) {
        step.alpha_grasp = static_cast<float>(randomico(0.1, 0.9));
      }

      if (!GraspInnerStep(s, sBest, step, solver, runData)) {
        stopped = true;
        break;
      }
    }
    if (stopped) {
      break;
    }

    if (runData.control == 1 && !S.empty()) {
      R = step.improv ? 1.0 : 0.0;
      UpdateQValue(S, st, at, R, lf, df);
    }

    step.current_time = static_cast<float>(get_time_in_seconds() - start_timeMH);
  }

  if (runData.control == 1 && runData.qtableSave == 1 && !S.empty()) {
    SaveQTable(S, st, method);
  }

  if (runData.debug > 0) {
    std::cout << "[DEBUG][MH] GRASP finalizado. Iteracoes=" << step.iter
              << ", Melhor OFV=" << sBest.ofv << std::endl;
  }
}

} // namespace rkolib::mh
