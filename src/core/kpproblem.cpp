#include <algorithm>
#include <fstream>
#include <functional>
#include <iostream>
#include <ranges>
#include <sstream>
#include <vector>

#include "rkolib/core/problem.hpp"

using namespace rkolib::core;

class KnapsackProblem : public IProblem {
private:
  int nItems = 0;
  int nObj = 1;
  double cap = 0.0;
  std::vector<double> w;
  std::vector<std::vector<double>> objectives; // Matriz de valores
  std::vector<double> b;                       // Apenas para Mono

public:
  KnapsackProblem() = default;
  ~KnapsackProblem() override = default;

  void load(const std::string &name) override {
    std::ifstream file(name);
    if (!file.is_open()) {
      throw ProblemIoException("File not found: " + name);
    }

    std::string line;
    std::getline(file, line);
    std::stringstream ss(line);

    ss >> nItems >> cap;
    if (!(ss >> nObj)) {
      nObj = 1;
    }

    std::cout << "[DEBUG] Loading: nItems=" << nItems << ", Cap=" << cap
              << ", nObj=" << nObj << std::endl;

    w.resize(nItems);

    if (nObj > 1) {
      objectives.assign(nObj, std::vector<double>(nItems));
      for (int i = 0; i < nItems; i++) {
        file >> w[i];
        for (int k = 0; k < nObj; k++) {
          file >> objectives[k][i];
        }
        if (i < 3) {
          std::cout << "[DEBUG] Item " << i << ": W=" << w[i]
                    << " Val1=" << objectives[0][i] << std::endl;
        }
      }
    } else {
      b.resize(nItems);
      for (int i = 0; i < nItems; i++) {
        file >> b[i] >> w[i];
        if (i < 3) {
          std::cout << "[DEBUG] Item " << i << ": Val=" << b[i]
                    << " W=" << w[i] << std::endl;
        }
      }
    }
  }

  void decode(TSol &s) const override {
    std::vector<std::pair<double, int>> items(nItems);
    for (int i = 0; i < nItems; ++i) {
      items[i] = {s.rk[i], i};
    }

    std::ranges::sort(items, std::greater{});

    double currentW = 0.0;

    if (s.objs.size() != static_cast<size_t>(nObj)) {
      s.objs.assign(nObj, 0.0);
    } else {
      std::ranges::fill(s.objs, 0.0);
    }

    auto addObjectives = [&](int idx) {
      if (nObj > 1) {
        for (int k = 0; k < nObj; k++) {
          s.objs[k] += objectives[k][idx];
        }
      } else {
        s.objs[0] += b[idx];
      }
    };

    for (const auto &[rk_val, idx] : items) {
      (void)rk_val;
      if (currentW + w[idx] > cap) {
        continue;
      }

      currentW += w[idx];
      addObjectives(idx);
    }

    if (nObj == 1) {
      s.ofv = -s.objs[0];
    }
  }

  [[nodiscard]] int getDimension() const override { return nItems; }
  [[nodiscard]] int getNumObjectives() const override { return nObj; }
};

REGISTER_RKO_PROBLEM(KnapsackProblem)
