/**
 * RKO Library - Elegant Solver Interface
 * Main orchestrator for optimization algorithms
 */

#pragma once

#include <functional>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "rkolib/core/data.hpp"
#include "rkolib/core/method.hpp"
#include "rkolib/core/problem.hpp"
#include "rkolib/core/scalarizer.hpp"

namespace rkolib {

/// @brief Immutable/initialization configuration for RkoSolver.
struct SolverConfig {
  std::string instance_path;
  std::string config_path = "config/yaml/config.yaml";
  std::string problem_lib_path;
  core::TRunData run_data{};
  std::vector<double> default_weights;
  std::vector<double> user_ideal_point;
  std::vector<double> user_nadir_point;
  bool fixed_ideal_point = false;
  bool fixed_nadir_point = false;
};

/// @brief Mutable runtime state and accumulated statistics for RkoSolver.
struct SolverState {
  core::TSol best_solution_global;
  double best_objective = std::numeric_limits<double>::infinity();
  double average_objective = 0.0;
  double best_time = 0.0;
  double total_time = 0.0;
  std::vector<double> objective_values;
  std::vector<core::ConvergencePoint> convergence_history;
  std::vector<double> ideal_point;
  std::vector<double> nadir_point;
  std::vector<double> cand_ideal_point;
  bool bounds_initialized = false;
};

/**
 * @brief Main solver class - orchestrates optimization process
 */
class RkoSolver {
public:
  RkoSolver();
  ~RkoSolver();

  void parseArguments(int argc, char *argv[]);
  void loadConfiguration(const std::string &configFile = "");
  void run();

  [[nodiscard]] core::TSol getBestSolution() const {
    core::TSol copy;

#pragma omp critical(pool_lock)
    {
      if (!SOLVER_POOL.empty()) {
        copy = SOLVER_POOL[0];
      } else {
        copy = state_.best_solution_global;
      }
    }
    return copy;
  }

  [[nodiscard]] const core::TRunData &getRunData() const {
    return config_.run_data;
  }
  [[nodiscard]] double getBestObjective() const {
    return state_.best_objective;
  }
  [[nodiscard]] double getAverageObjective() const {
    return state_.average_objective;
  }

  void decodeSolution(core::TSol &sol, const std::vector<double> &lambda = {});

  [[nodiscard]] int getProblemDimension() const;
  [[nodiscard]] int getNumObjectives() const;
  [[nodiscard]] const std::vector<double> &getIdealPoint() const {
    return state_.ideal_point;
  }
  [[nodiscard]] const std::vector<double> &getNadirPoint() const {
    return state_.nadir_point;
  }

  void initReferencePoints(int nObj);

private:
  struct AlgorithmEntry {
    std::string name;
    std::function<void(const core::TRunData &, RkoSolver &)> function;
  };

  void initializeRegistry();
  void validateConfiguration() const;
  void loadProblemData();
  void unloadProblemLibrary();
  void initializeStatistics();
  void executeRun(int runIndex);
  void executeParallelMethods(double startTime, core::TSol &bestSolutionRun,
                              unsigned int baseSeed);
  void updateStatistics(const core::TSol &runSolution, double startTime,
                        double endTime);
  void computeFinalStatistics();
  void displayResults() const;
  void cleanup() const;
  void syncReferencePointsAndPool(core::TSol *bestRunSol = nullptr);

  [[nodiscard]] std::string getActiveName(int index) const;
  [[nodiscard]] std::function<void(const core::TRunData &, RkoSolver &)>
  getActiveFunction(int index) const;

  SolverConfig config_;
  SolverState state_;
  std::shared_ptr<core::IProblem> problem_instance_;
  void *lib_handle_ = nullptr;
  std::vector<AlgorithmEntry> algorithm_registry_;
  std::vector<int> activate_methods_;
  int num_active_methods_ = 0;
  std::unique_ptr<core::IScalarizer> scalarizer_ =
      std::make_unique<core::NormalizedWeightedTchebycheff>();
  std::mutex mtx_;
};

} // namespace rkolib
