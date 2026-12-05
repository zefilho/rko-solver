#pragma once

#include <filesystem>
#include <string_view>
#include <vector>

#include "rkolib/core/data.hpp"

namespace rkolib::core {

/// @brief State and parameters for Q-Learning cosine annealing with warm restarts.
struct QlCosineSchedule {
  int ti = 1;
  int restart_epsilon = 1;
  float epsilon_max = 1.0f;
  float epsilon_min = 0.1f;
  double epsilon = 0.95;
  double lf = 0.0;
  double df = 0.8;
};

void PrintPolicy(const std::vector<TState> &S, int st);

bool SaveQTable(const std::vector<TState> &S, int st, std::string_view method,
                const std::filesystem::path &out_dir = "results");

bool LoadQTable(std::vector<TState> &S, std::string_view method,
                const std::filesystem::path &out_dir = "results");

void CreateStates(const std::vector<std::vector<double>> &parameters,
                  int &numStates, int numPar, std::vector<TState> &S);

[[nodiscard]] int ChooseAction(const std::vector<TState> &S, int st,
                               double epsilon);

void UpdateMaxQ(std::vector<TState> &S, int st);

void UpdateQValue(std::vector<TState> &S, int &st, int at, double R, double lf,
                  double df);

[[nodiscard]] double ComputeDelta(double oldBest, double newBest,
                                  double delta_max = 0.1);

void SetQLParameter(float current_time, int max_time,
                    QlCosineSchedule &schedule);

void SetQLParameter(double &epsilon, double &lf, double &df, double cycleTime,
                    float currentTime, float delta, double epsilon_min = 0.1);

} // namespace rkolib::core
