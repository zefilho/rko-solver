#include "rkolib/mh/ipr.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <ranges>
#include <type_traits>
#include <vector>

#include "rkolib/core/method.hpp"
#include "rkolib/core/qlearning.hpp"
#include "rkolib/core/solver.hpp"

namespace rkolib::mh {

using namespace rkolib::core;

enum class PRType {
  kOneWay = 0,
  kBackForth = 1,
  kMixed = 2,
  kGrapr = 3,
  kTruncated = 4,
  kExternal = 5
};

static constexpr double IPR_TRUNC_FRAC = 0.5; // truncated PR: fraction of path explored
static constexpr double IPR_RCL_FRAC   = 0.3; // GRAPR: fraction of candidate moves in RCL

static bool IPRTimeIsOver(const TRunData &runData, double start_timeMH) {
  return SOLVER_SHOULD_STOP ||
         (get_time_in_seconds() - start_timeMH) >= GetEffectiveCycleTime(runData);
}

static std::vector<int> IPRDifferentBlocks(const TSol &a, const TSol &b,
                                           int blockSize, int numBlock, int n) {
  std::vector<int> blocks;
  blocks.reserve(numBlock);
  for (int bl = 0; bl < numBlock; bl++) {
    int ini = bl * blockSize;
    int fim = std::min(ini + blockSize, n);
    for (int k = ini; k < fim; k++) {
      if (a.rk[k] != b.rk[k]) {
        blocks.push_back(bl);
        break;
      }
    }
  }
  return blocks;
}

static void IPRApplyBlock(TSol &s, const TSol &guide, int bl,
                          int blockSize, int n, bool external) {
  int ini = bl * blockSize;
  int fim = std::min(ini + blockSize, n);
  for (int k = ini; k < fim; k++) {
    if (!external) {
      s.rk[k] = guide.rk[k];
    } else {
      s.rk[k] = std::clamp(1.0 - guide.rk[k], 0.0, 0.999999);
    }
  }
}

struct IprConfig {
  int block_size = 1;
  int num_block = 1;
  int dim = 0;
  int max_steps = 0;
  bool external = false;
  bool randomized = false;
  double start_time_mh = 0.0;
};

static int IPRSelectMove(const TSol &s, const TSol &guide,
                         const std::vector<int> &cand, const IprConfig &cfg,
                         TSol &chosen, RkoSolver &solver) {
  const auto numCand = static_cast<int>(cand.size());
  std::vector<TSol> neigh(numCand);
  std::vector<int> order(numCand);

  for (int c = 0; c < numCand; c++) {
    neigh[c] = s;
    IPRApplyBlock(neigh[c], guide, cand[c], cfg.block_size, cfg.dim,
                  cfg.external);
    solver.decodeSolution(neigh[c]);
    order[c] = c;
  }

  int pick = 0;
  if (!cfg.randomized) {
    for (int c = 1; c < numCand; c++) {
      if (neigh[c].ofv < neigh[pick].ofv) {
        pick = c;
      }
    }
  } else {
    std::ranges::sort(order, [&neigh](int x, int y) {
      return neigh[x].ofv < neigh[y].ofv;
    });

    const int rclSize =
        std::max(1, static_cast<int>(std::ceil(IPR_RCL_FRAC * numCand)));
    pick = order[irandomico(0, rclSize - 1)];
  }

  chosen = neigh[pick];
  return pick;
}

static TSol IPRPathOneWay(const TSol &start, const TSol &guide,
                          const IprConfig &cfg, const TRunData &runData,
                          RkoSolver &solver) {
  TSol bestPath = start;
  bestPath.ofv = std::numeric_limits<double>::infinity();

  std::vector<int> cand =
      IPRDifferentBlocks(start, guide, cfg.block_size, cfg.num_block, cfg.dim);

  int numSteps = cfg.external ? static_cast<int>(cand.size())
                              : static_cast<int>(cand.size()) - 1;
  if (numSteps > cfg.max_steps) {
    numSteps = cfg.max_steps;
  }

  TSol sCurrent = start;
  TSol sNext;
  for (int step = 0; step < numSteps; step++) {
    const int pick = IPRSelectMove(sCurrent, guide, cand, cfg, sNext, solver);

    sCurrent = sNext;
    cand.erase(cand.begin() + pick);

    if (sCurrent.ofv < bestPath.ofv) {
      bestPath = sCurrent;
    }

    if (IPRTimeIsOver(runData, cfg.start_time_mh)) {
      break;
    }
  }

  return bestPath;
}

static TSol IPRPathMixed(const TSol &atual, const TSol &guia,
                         const IprConfig &cfg, const TRunData &runData,
                         RkoSolver &solver) {
  TSol bestPath = atual;
  bestPath.ofv = std::numeric_limits<double>::infinity();

  TSol sA = atual;
  TSol sB = guia;
  TSol sNext;

  std::vector<int> cand =
      IPRDifferentBlocks(sA, sB, cfg.block_size, cfg.num_block, cfg.dim);

  bool forward = true;
  while (cand.size() > 1) {
    TSol *I = forward ? &sA : &sB;
    const TSol *G = forward ? &sB : &sA;

    const int pick = IPRSelectMove(*I, *G, cand, cfg, sNext, solver);

    *I = sNext;
    cand.erase(cand.begin() + pick);

    if (I->ofv < bestPath.ofv) {
      bestPath = *I;
    }

    forward = !forward;

    if (IPRTimeIsOver(runData, cfg.start_time_mh)) {
      break;
    }
  }

  return bestPath;
}

[[nodiscard]] static bool IsDominatedBy(const TSol &candidate,
                                        const TSol &other) {
  if (candidate.objs.size() != other.objs.size() || candidate.objs.empty()) {
    return false;
  }
  bool strictly_better = false;
  for (size_t k = 0; k < candidate.objs.size(); ++k) {
    if (other.objs[k] > candidate.objs[k] + 1e-9) {
      return false;
    }
    if (other.objs[k] < candidate.objs[k] - 1e-9) {
      strictly_better = true;
    }
  }
  return strictly_better;
}

// -------------------------------------------------------------------------
// Main Algorithm: IPR
// -------------------------------------------------------------------------
void IPR(const TRunData &runData, RkoSolver &solver) {
  const char *method = "IPR";

  float currentTime = 0.0f;
  const double start_timeMH = get_time_in_seconds();

  TSol bestIPR;
  bestIPR.ofv = std::numeric_limits<double>::infinity();

  // Parâmetros offline padrão
  double alphaBlock = 0.10;
  PRType typePR = PRType::kOneWay;

  // Parâmetros do Q-Learning
  std::vector<TState> S;
  int numPar = 2;
  int numStates = 0;
  int iCurr = 0;
  double epsilon = 0.0;
  double lf = 0.0;
  double df = 0.0;
  double R = 0.0;
  float delta = 0.0f;
  double epsilon_min = 0.1;
  int st = 0;
  int at = 0;

  // Espaço de estados lido dos YAMLs com fallback padrão (Tabela 3)
  std::vector<std::vector<double>> parameters(numPar);
  readParametersYaml(method, runData.control, parameters, numPar);
  if (parameters[0].empty()) {
    parameters[0] = (runData.control == 0)
                        ? std::vector<double>{0.10}
                        : std::vector<double>{0.05, 0.10, 0.20};
  }
  if (parameters[1].empty()) {
    parameters[1] =
        (runData.control == 0)
            ? std::vector<double>{static_cast<double>(PRType::kOneWay)}
            : std::vector<double>{static_cast<double>(PRType::kOneWay),
                                  static_cast<double>(PRType::kBackForth),
                                  static_cast<double>(PRType::kMixed),
                                  static_cast<double>(PRType::kGrapr),
                                  static_cast<double>(PRType::kTruncated),
                                  static_cast<double>(PRType::kExternal)};
  }

  if (runData.control == 0) {
    alphaBlock = parameters[0][0];
    typePR = static_cast<PRType>(std::lround(parameters[1][0]));
  } else if (runData.control == 1) {
    CreateStates(parameters, numStates, numPar, S);
    if (runData.qtableLoad == 1) {
      LoadQTable(S, method);
    }

    epsilon = 0.95;
    delta = 0.0f;

    st = irandomico(0, numStates - 1);
    iCurr = st;
    if (!S.empty()) {
      alphaBlock = S[iCurr].par[0];
      typePR = static_cast<PRType>(std::lround(S[iCurr].par[1]));
    }
  }

  if (runData.debug > 0) {
    std::cout << "[DEBUG][MH] IPR iniciado." << std::endl;
  }

  int n = solver.getProblemDimension();

  while (currentTime < GetEffectiveCycleTime(runData) && !SOLVER_SHOULD_STOP) {
    TSol atual;
    TSol guia;
    bool pool_ok = false;

    #pragma omp critical(pool_lock)
    {
      if (const int poolSize = static_cast<int>(SOLVER_POOL.size());
          poolSize >= 2) {
        int k1 = 0;
        int k2 = 0;
        do {
          k1 = irandomico(0, poolSize - 1);
          k2 = irandomico(0, poolSize - 1);
        } while (k1 == k2);

        atual = SOLVER_POOL[k1];
        guia = SOLVER_POOL[k2];
        pool_ok = true;
      }
    }

    // Aguarda o pool ter ao menos 2 soluções sem encerrar a thread
    if (!pool_ok) {
      currentTime = static_cast<float>(get_time_in_seconds() - start_timeMH);
      continue;
    }

    // Q-Learning: escolha online de (alphaBlock, typePR)
    if (runData.control == 1 && !S.empty()) {
      SetQLParameter(epsilon, lf, df,
                     GetEffectiveCycleTime(runData),
                     currentTime, delta, epsilon_min);
      delta = 0.0f;

      at = ChooseAction(S, st, epsilon);
      if (at >= 0 && at < static_cast<int>(S[st].Ai.size())) {
        iCurr = S[st].Ai[at];
        alphaBlock = S[iCurr].par[0];
        typePR = static_cast<PRType>(std::lround(S[iCurr].par[1]));
      }
    }

    const int blockSize =
        std::clamp(static_cast<int>(std::ceil(n * alphaBlock)), 1, n);
    const int numBlock = (n + blockSize - 1) / blockSize;
    const auto numDiff = static_cast<int>(
        IPRDifferentBlocks(atual, guia, blockSize, numBlock, n).size());

    TSol bestPath = atual;
    bestPath.ofv = std::numeric_limits<double>::infinity();

    if (numDiff > 0) {
      IprConfig cfg{
          .block_size = blockSize,
          .num_block = numBlock,
          .dim = n,
          .max_steps = numDiff,
          .external = false,
          .randomized = false,
          .start_time_mh = start_timeMH,
      };
      using enum PRType;
      switch (typePR) {
      case kOneWay:
        bestPath = IPRPathOneWay(atual, guia, cfg, runData, solver);
        break;
      case kBackForth: {
        const auto xF = IPRPathOneWay(atual, guia, cfg, runData, solver);
        if (!IPRTimeIsOver(runData, start_timeMH)) {
          const auto xB = IPRPathOneWay(guia, atual, cfg, runData, solver);
          bestPath = (xF.ofv <= xB.ofv) ? xF : xB;
        } else {
          bestPath = xF;
        }
        break;
      }
      case kMixed:
        bestPath = IPRPathMixed(atual, guia, cfg, runData, solver);
        break;
      case kGrapr:
        cfg.randomized = true;
        bestPath = IPRPathOneWay(atual, guia, cfg, runData, solver);
        break;
      case kTruncated:
        cfg.max_steps =
            std::max(1, static_cast<int>(std::ceil(IPR_TRUNC_FRAC * numDiff)));
        bestPath = IPRPathOneWay(atual, guia, cfg, runData, solver);
        break;
      case kExternal:
        cfg.external = true;
        bestPath = IPRPathOneWay(atual, guia, cfg, runData, solver);
        break;
      }
    }

    if (SOLVER_SHOULD_STOP) {
      break;
    }

    if (bestPath.ofv < std::numeric_limits<double>::infinity()) {
      if (bestPath.ofv < bestIPR.ofv) {
        if (bestIPR.ofv < std::numeric_limits<double>::infinity()) {
          delta = static_cast<float>(ComputeDelta(bestIPR.ofv, bestPath.ofv));
        }
        bestIPR = bestPath;

        if (runData.debug > 0) {
          std::cout << "[DEBUG][MH] IPR (type="
                    << static_cast<std::underlying_type_t<PRType>>(typePR)
                    << ", alpha=" << alphaBlock
                    << ") encontrou nova melhor solucao: ofv=" << bestIPR.ofv
                    << std::endl;
        }
      }
      const bool better_than_both =
          bestPath.ofv < std::min(atual.ofv, guia.ofv);
      const bool pareto_mo_eligible =
          (bestPath.objs.size() > 1 && runData.poolUpdateMethod > 0 &&
           !IsDominatedBy(bestPath, atual) && !IsDominatedBy(bestPath, guia));
      if (better_than_both || pareto_mo_eligible) {
        UpdatePoolSolutions(bestPath, method, runData.debug,
                            runData.poolUpdateMethod);
      }
    }

    // Q-Learning: recompensa binária e atualização da Q-Table (somente se numDiff > 0)
    if (runData.control == 1 && !S.empty() && numDiff > 0) {
      R = (bestPath.ofv < std::min(atual.ofv, guia.ofv)) ? 1.0 : 0.0;
      UpdateQValue(S, st, at, R, lf, df);
    }

    currentTime = static_cast<float>(get_time_in_seconds() - start_timeMH);
  }

  if (runData.control == 1 && runData.qtableSave == 1 && !S.empty()) {
    SaveQTable(S, st, method);
  }

  if (runData.debug > 0) {
    std::cout << "[DEBUG][MH] IPR finalizado. Melhor OFV=" << bestIPR.ofv << std::endl;
  }
}

} // namespace rkolib::mh