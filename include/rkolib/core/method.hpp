#pragma once

#include <algorithm>
#include <cmath>
#include <string_view>
#include <vector>

#include "rkolib/core/context.hpp"
#include "rkolib/core/data.hpp"

namespace rkolib {
class RkoSolver;
}

namespace rkolib::core {

// -----------------------------------------------------------------------------
// General Utilities
// -----------------------------------------------------------------------------
[[nodiscard]] bool sortByFitness(const TSol &lhs, const TSol &rhs);

[[nodiscard]] inline double randomico(double min, double max) noexcept {
  return SOLVER_RNG.nextDouble(min, max);
}
[[nodiscard]] inline int irandomico(int min, int max) noexcept {
  return SOLVER_RNG.nextInt(min, max);
}
[[nodiscard]] double get_time_in_seconds();

[[nodiscard]] inline double ReflectKey(double v) noexcept {
  if (std::abs(v) > 1e6) {
    v = std::fmod(v, 2.0);
  }
  while (v < 0.0 || v >= 1.0) {
    if (v < 0.0) {
      v = -v;
    }
    if (v >= 1.0) {
      v = 2.0 - v;
    }
  }
  return std::min(v, 0.999999999999);
}

// -----------------------------------------------------------------------------
// Solution & Pool Management
// -----------------------------------------------------------------------------
void CreateInitialSolutions(TSol &s, int n);
void CreatePoolSolutions(rkolib::RkoSolver &solver, int sizePool);
void UpdatePoolSolutions(TSol s, std::string_view mh, int debug,
                         int updateMethod);

// -----------------------------------------------------------------------------
// Local Searches & Metaheuristics Components
// -----------------------------------------------------------------------------
void ShakeSolution(TSol &s, float betaMin, float betaMax, int n);

[[nodiscard]] TSol Blending(TSol &s1, TSol &s2, double factor, int n);

void NelderMeadSearch(TSol &x1, rkolib::RkoSolver &solver);

void SwapLS(TSol &s, rkolib::RkoSolver &solver, const int &strategy,
            std::vector<int> &RKorder);
void InvertLS(TSol &s, rkolib::RkoSolver &solver, const int &strategy,
              std::vector<int> &RKorder);
void FareyLS(TSol &s, rkolib::RkoSolver &solver, const int &strategy,
             std::vector<int> &RKorder);
void ChaosLS(TSol &s, rkolib::RkoSolver &solver, const int &strategy);

void RVND(TSol &s, rkolib::RkoSolver &solver, const int &strategy,
          std::vector<int> &RKorder);

// -----------------------------------------------------------------------------
// IO / Config
// -----------------------------------------------------------------------------
void readParameters(std::string_view method, int control,
                    std::vector<std::vector<double>> &parameters, int numPar);

void readParametersYaml(std::string_view method, int control,
                        std::vector<std::vector<double>> &parameters,
                        int numPar);

} // namespace rkolib::core
