#include <algorithm>
#include <fstream>
#include <iostream>
#include <ranges>
#include <sstream>
#include <vector>

#include "rkolib/core/problem.hpp"

class TspProblem : public rkolib::core::IProblem {
private:
  int nCities = 0;
  int nObj = 1;

  std::vector<std::vector<std::vector<double>>> costMatrices;

public:
  TspProblem() = default;
  ~TspProblem() override = default;

  void load(const std::string &name) override {
    std::ifstream file(name);
    if (!file.is_open()) {
      throw rkolib::core::ProblemIoException("File not found: " + name);
    }

    std::string line;
    std::getline(file, line);
    std::stringstream ss(line);

    ss >> nCities;
    if (!(ss >> nObj)) {
      nObj = 1;
    }

    std::cout << "[DEBUG] Loading TSP: nCities=" << nCities << ", nObj=" << nObj
              << std::endl;

    costMatrices.assign(nObj, std::vector<std::vector<double>>(
                                  nCities, std::vector<double>(nCities, 0.0)));

    for (int k = 0; k < nObj; k++) {
      if (nObj > 1) {
        std::cout << "[DEBUG] Lendo matriz para o Objetivo " << k + 1
                  << std::endl;
      }

      for (int i = 0; i < nCities; i++) {
        for (int j = 0; j < nCities; j++) {
          file >> costMatrices[k][i][j];
        }
      }
    }
  }

  void decode(rkolib::core::TSol &s) const override {
    std::vector<std::pair<double, int>> tour(nCities);
    for (int i = 0; i < nCities; ++i) {
      tour[i] = {s.rk[i], i};
    }

    std::ranges::sort(tour);

    if (s.objs.size() != static_cast<size_t>(nObj)) {
      s.objs.assign(nObj, 0.0);
    } else {
      std::ranges::fill(s.objs, 0.0);
    }

    for (int i = 0; i < nCities - 1; ++i) {
      const int from = tour[i].second;
      const int to = tour[i + 1].second;

      for (int k = 0; k < nObj; k++) {
        s.objs[k] += costMatrices[k][from][to];
      }
    }

    const int lastNode = tour[nCities - 1].second;
    const int firstNode = tour[0].second;
    for (int k = 0; k < nObj; k++) {
      s.objs[k] += costMatrices[k][lastNode][firstNode];
    }

    if (nObj == 1) {
      s.ofv = s.objs[0];
    }
  }

  [[nodiscard]] int getDimension() const override { return nCities; }
  [[nodiscard]] int getNumObjectives() const override { return nObj; }
};

REGISTER_RKO_PROBLEM(TspProblem)
