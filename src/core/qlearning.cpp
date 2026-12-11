#include "rkolib/core/qlearning.hpp"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <format>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <numbers>
#include <omp.h>
#include <sstream>
#include <stdexcept>

#include "rkolib/core/method.hpp"

namespace fs = std::filesystem;

namespace rkolib::core {

namespace {

[[nodiscard]] fs::path BuildQTablePath(std::string_view method,
                                       const fs::path &out_dir) {
  const fs::path filename = std::format("QTable_{}.txt", method);
  return out_dir.empty() ? filename : (out_dir / filename);
}

[[nodiscard]] fs::path BuildQTablePathForCopy(std::string_view method,
                                              int copy_index, int copy_total,
                                              const fs::path &out_dir) {
  if (copy_total <= 1) {
    return BuildQTablePath(method, out_dir);
  }
  const fs::path filename =
      std::format("QTable_{}_{}.txt", method, copy_index);
  return out_dir.empty() ? filename : (out_dir / filename);
}

[[nodiscard]] bool ParseActionQPair(std::string_view token, int expected_target,
                                    double &q_val) {
  const size_t colon_pos = token.find(':');
  if (colon_pos == std::string_view::npos) {
    return false;
  }

  try {
    const int target = std::stoi(std::string(token.substr(0, colon_pos)));
    const double parsed_q = std::stod(std::string(token.substr(colon_pos + 1)));
    if (target != expected_target || !std::isfinite(parsed_q)) {
      return false;
    }
    q_val = parsed_q;
    return true;
  } catch (const std::invalid_argument &) {
    return false;
  } catch (const std::out_of_range &) {
    return false;
  }
}

[[nodiscard]] int
CalculateTotalStates(const std::vector<std::vector<double>> &parameters,
                     int num_par) {
  if (parameters.empty()) {
    return 0;
  }

  auto total = static_cast<int>(parameters[0].size());
  for (int i = 1; i < num_par; ++i) {
    total *= static_cast<int>(parameters[i].size());
  }
  return total;
}

void InitializeStateVector(std::vector<TState> &S, int num_states,
                           int num_par) {
  S.clear();
  S.reserve(num_states);

  for (int i = 0; i < num_states; ++i) {
    TState s_aux;
    s_aux.label = i;
    s_aux.par.resize(num_par);
    s_aux.ci = 0;
    s_aux.numN = 0;
    s_aux.Ai.clear();
    s_aux.Qa.clear();
    s_aux.sumQ = 0;
    s_aux.maxQ = -std::numeric_limits<double>::infinity();
    s_aux.minA = 0;
    s_aux.maxA = 0;
    S.emplace_back(std::move(s_aux));
  }
}

void MapParametersToStates(std::vector<TState> &S,
                           const std::vector<std::vector<double>> &parameters,
                           int num_par, int num_states) {
  int n_c = 1;
  for (int j = 0; j < num_par; ++j) {
    n_c *= static_cast<int>(parameters[j].size());

    int den = (num_states / n_c);
    if (den == 0) {
      den = 1;
    }

    for (int i = 0; i < num_states; ++i) {
      const int column_index =
          (i / den) % static_cast<int>(parameters[j].size());
      S[i].par[j] = parameters[j][column_index];
    }
  }
}

void BuildStateConnections(std::vector<TState> &S,
                           const std::vector<std::vector<double>> &parameters,
                           int num_par, int num_states) {
  if (num_par <= 0 || num_states <= 0 || S.empty()) {
    return;
  }

  std::vector<int> stride(num_par);
  int prod = 1;
  for (int j = 0; j < num_par; ++j) {
    prod *= static_cast<int>(parameters[j].size());
    stride[j] = (prod > 0) ? (num_states / prod) : 1;
  }

  for (int i = 0; i < static_cast<int>(S.size()); ++i) {
    std::vector<int> targets;
    targets.reserve(1 + 2 * num_par);

    targets.emplace_back(i);

    for (int j = 0; j < num_par; ++j) {
      const auto size = static_cast<int>(parameters[j].size());
      const int idx = (i / stride[j]) % size;

      if (idx > 0) {
        targets.emplace_back(i - stride[j]);
      }
      if (idx < size - 1) {
        targets.emplace_back(i + stride[j]);
      }
    }

    for (int target : targets) {
      S[i].Ai.emplace_back(target);
      const double q0 = randomico(0.005, 0.01);
      S[i].Qa.emplace_back(q0);

      if (q0 > S[i].maxQ) {
        S[i].maxQ = q0;
        S[i].maxA = static_cast<int>(S[i].Ai.size()) - 1;
      }
    }
  }
}

} // namespace

void PrintPolicy(const std::vector<TState> &S, int st) {
  std::cout << std::format("Policy for state {}:", st) << std::endl;

  for (size_t i = 0; i < S.size(); ++i) {
    std::cout << std::format("\n i = {}: \t", i);
    for (size_t j = 0; j < S[i].Ai.size(); ++j) {
      std::cout << std::format("{} ({:.2f}) \t", S[i].Ai[j], S[i].Qa[j]);
    }
  }
}

bool SaveQTable(const std::vector<TState> &S, int st, std::string_view method,
                const fs::path &out_dir) {
  if (S.empty() || S[0].par.empty()) {
    return false;
  }

  bool success = false;
#pragma omp critical(qtable_io_lock)
  {
    try {
      if (!out_dir.empty() && !fs::exists(out_dir)) {
        fs::create_directories(out_dir);
      }

      const auto copy_info =
          SolverContext::instance().getCurrentThreadCopyInfo();
      const fs::path filepath = BuildQTablePathForCopy(
          method, copy_info.copy_index, copy_info.copy_total, out_dir);
      std::ofstream out(filepath, std::ios::trunc);
      if (out.is_open()) {
        out << std::setprecision(10);
        out << "numStates " << S.size() << "\n";
        out << "numPar " << S[0].par.size() << "\n";
        out << "lastState " << st << "\n";

        for (size_t i = 0; i < S.size(); ++i) {
          out << "S " << i;
          for (double p_val : S[i].par) {
            out << " " << p_val;
          }
          out << "\n";

          out << "A " << S[i].Ai.size();
          for (size_t k = 0; k < S[i].Ai.size() && k < S[i].Qa.size(); ++k) {
            out << " " << S[i].Ai[k] << ":" << S[i].Qa[k];
          }
          out << "\n";
        }

        success = out.good();
      }
    } catch (const fs::filesystem_error &e) {
      std::cerr << "[Warning][QLearning] Filesystem error saving QTable ("
                << method << "): " << e.what() << "\n";
      success = false;
    } catch (const std::ios_base::failure &e) {
      std::cerr << "[Warning][QLearning] IO error saving QTable (" << method
                << "): " << e.what() << "\n";
      success = false;
    }
  }
  return success;
}

[[nodiscard]] static bool ReadQTableState(std::istream &in,
                                          size_t expected_idx,
                                          const TState &state,
                                          std::vector<double> &qa_out) {
  std::string tag;
  if (size_t state_idx = 0;
      !(in >> tag >> state_idx) || tag != "S" || state_idx != expected_idx) {
    return false;
  }

  for (const double expected_par : state.par) {
    if (double p_val = 0.0;
        !(in >> p_val) || std::fabs(p_val - expected_par) > 1e-9) {
      return false;
    }
  }

  size_t num_actions = 0;
  if (!(in >> tag >> num_actions) || tag != "A" ||
      num_actions != state.Ai.size() || num_actions != state.Qa.size()) {
    return false;
  }

  qa_out.resize(num_actions, 0.0);
  for (size_t k = 0; k < num_actions; ++k) {
    if (std::string pair_token;
        !(in >> pair_token) ||
        !ParseActionQPair(pair_token, state.Ai[k], qa_out[k])) {
      return false;
    }
  }
  return true;
}

[[nodiscard]] static bool
ParseQTableBody(std::istream &in, const std::vector<TState> &S,
                std::vector<std::vector<double>> &loaded_qa) {
  for (size_t i = 0; i < S.size(); ++i) {
    if (!ReadQTableState(in, i, S[i], loaded_qa[i])) {
      return false;
    }
  }
  return true;
}

bool LoadQTable(std::vector<TState> &S, std::string_view method,
                const fs::path &out_dir) {
  if (S.empty() || S[0].par.empty()) {
    return false;
  }

  bool loaded = false;
#pragma omp critical(qtable_io_lock)
  {
    const auto copy_info =
        SolverContext::instance().getCurrentThreadCopyInfo();
    fs::path filepath = BuildQTablePathForCopy(
        method, copy_info.copy_index, copy_info.copy_total, out_dir);
    if (copy_info.copy_total > 1 && !fs::exists(filepath)) {
      // Fallback to shared base QTable_<MH>.txt if per-copy file does not exist yet
      filepath = BuildQTablePath(method, out_dir);
    }
    std::ifstream in(filepath);
    if (in.is_open()) {
      std::string tag;
      size_t file_num_states = 0;
      size_t file_num_par = 0;
      int file_last_state = 0;

      bool header_ok = true;
      if (!(in >> tag >> file_num_states) || tag != "numStates") {
        header_ok = false;
      }
      if (header_ok && (!(in >> tag >> file_num_par) || tag != "numPar")) {
        header_ok = false;
      }
      if (header_ok &&
          (!(in >> tag >> file_last_state) || tag != "lastState")) {
        header_ok = false;
      }

      if (header_ok && file_num_states == S.size() &&
          file_num_par == S[0].par.size()) {
        std::vector<std::vector<double>> loaded_qa(S.size());
        if (ParseQTableBody(in, S, loaded_qa)) {
          for (size_t i = 0; i < S.size(); ++i) {
            S[i].Qa = std::move(loaded_qa[i]);
            UpdateMaxQ(S, static_cast<int>(i));
          }
          loaded = true;
        }
      }
    }
  }
  return loaded;
}

void CreateStates(const std::vector<std::vector<double>> &parameters,
                  int &numStates, int numPar, std::vector<TState> &S) {
#pragma omp critical
  {
    numStates = CalculateTotalStates(parameters, numPar);
    InitializeStateVector(S, numStates, numPar);
    MapParametersToStates(S, parameters, numPar, numStates);
    BuildStateConnections(S, parameters, numPar, numStates);
  }
}

int ChooseAction(const std::vector<TState> &S, int st, double epsilon) {
  if (randomico(0, 1) <= 1.0 - epsilon) {
    return S[st].maxA;
  }
  if (!S[st].Ai.empty()) {
    return irandomico(0, static_cast<int>(S[st].Ai.size()) - 1);
  }
  return 0;
}

double ComputeDelta(double oldBest, double newBest, double delta_max) {
  if (newBest >= oldBest) {
    return 0.0;
  }

  const double den = std::fabs(oldBest);
  if (den < 1e-12) {
    return delta_max;
  }

  const double d = (oldBest - newBest) / den;
  return (d > delta_max) ? delta_max : d;
}

void SetQLParameter(float current_time, int max_time,
                    QlCosineSchedule &schedule) {
  schedule.ti = std::max(1, static_cast<int>(max_time * 0.1));

  if (current_time >= schedule.restart_epsilon * schedule.ti) {
    schedule.restart_epsilon++;
    schedule.epsilon_max =
        std::max(schedule.epsilon_min, schedule.epsilon_max - 0.1f);
    schedule.epsilon = schedule.epsilon_max;
  } else {
    const double phase =
        (static_cast<int>(current_time) % schedule.ti) /
        static_cast<double>(schedule.ti);
    schedule.epsilon =
        schedule.epsilon_min +
        0.5 * (schedule.epsilon_max - schedule.epsilon_min) *
            (1.0 + std::cos(phase * std::numbers::pi));
  }

  schedule.lf =
      std::max(0.01, 1.0 - (0.9 * static_cast<double>(current_time) /
                            static_cast<double>(max_time)));
  schedule.df = 0.8;
}

void SetQLParameter(double &epsilon, double &lf, double &df, double cycleTime,
                    float currentTime, float delta, double epsilon_min) {
  const double d = std::clamp(static_cast<double>(delta), 0.0, 1.0);
  const double safeCycleTime = std::max(1e-6, cycleTime);

  epsilon = std::max(epsilon_min, epsilon * (1.0 - d));
  lf = std::max(0.01,
                1.0 - (0.9 * static_cast<double>(currentTime) / safeCycleTime));
  df = 0.8;
}

void UpdateMaxQ(std::vector<TState> &S, int st) {
  if (st < 0 || st >= static_cast<int>(S.size()) || S[st].Qa.empty()) {
    return;
  }

  S[st].maxA = 0;
  S[st].maxQ = S[st].Qa[0];
  for (size_t k = 1; k < S[st].Qa.size(); ++k) {
    if (S[st].Qa[k] > S[st].maxQ) {
      S[st].maxQ = S[st].Qa[k];
      S[st].maxA = static_cast<int>(k);
    }
  }
}

void UpdateQValue(std::vector<TState> &S, int &st, int at, double R, double lf,
                  double df) {
  if (st < 0 || st >= static_cast<int>(S.size())) {
    return;
  }
  if (at < 0 || at >= static_cast<int>(S[st].Ai.size()) ||
      at >= static_cast<int>(S[st].Qa.size())) {
    return;
  }

  const int st_1 = S[st].Ai[at];
  if (st_1 < 0 || st_1 >= static_cast<int>(S.size())) {
    return;
  }

  S[st].Qa[at] += lf * (R + df * S[st_1].maxQ - S[st].Qa[at]);

  if (S[st].Qa[at] > S[st].maxQ) {
    S[st].maxQ = S[st].Qa[at];
    S[st].maxA = at;
  } else if (at == S[st].maxA) {
    UpdateMaxQ(S, st);
  }

  st = st_1;
}

} // namespace rkolib::core
