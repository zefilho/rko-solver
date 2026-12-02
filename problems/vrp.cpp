#include <algorithm>
#include <cmath>
#include <fstream>
#include <iostream>
#include <ranges>
#include <span>
#include <sstream>
#include <vector>

#include "rkolib/core/problem.hpp"

class VrpFairnessProblem : public rkolib::core::IProblem {
private:
  int numNodes = 0;    // Depósito + Clientes
  int numVehicles = 0; // Quantidade de Motoristas (Stakeholders)
  std::vector<std::vector<double>> distMatrix;

public:
  VrpFairnessProblem() = default;
  ~VrpFairnessProblem() override = default;

  void load(const std::string &name) override {
    std::ifstream file(name);
    if (!file.is_open()) {
      throw rkolib::core::ProblemIoException("File not found: " + name);
    }

    std::string line;
    std::getline(file, line);
    std::stringstream ss(line);
    ss >> numNodes >> numVehicles;

    std::cout << "[VRP Plugin] Loaded: " << numNodes - 1 << " clients, "
              << numVehicles << " vehicles.\n";

    distMatrix.assign(numNodes, std::vector<double>(numNodes, 0.0));
    for (int i = 0; i < numNodes; i++) {
      for (int j = 0; j < numNodes; j++) {
        file >> distMatrix[i][j];
      }
    }
  }

  void decode(rkolib::core::TSol &s) const override {
    const int numClients = numNodes - 1;

    std::vector<std::pair<double, int>> giantTour(numClients);
    for (int i = 0; i < numClients; ++i) {
      giantTour[i] = {s.rk[i], i + 1};
    }
    std::ranges::sort(giantTour);

    s.objs.assign(numVehicles, 0.0);

    const auto clientsPerVehicle = static_cast<int>(
        std::ceil(static_cast<double>(numClients) / numVehicles));
    int currentClientIdx = 0;

    for (int v = 0; v < numVehicles; ++v) {
      int currentLocation = 0;
      double routeDistance = 0.0;

      const int count =
          std::min(clientsPerVehicle, numClients - currentClientIdx);
      for (const auto &entry :
           std::span(giantTour).subspan(currentClientIdx, count)) {
        const int nextLocation = entry.second;
        routeDistance += distMatrix[currentLocation][nextLocation];
        currentLocation = nextLocation;
      }
      currentClientIdx += count;

      routeDistance += distMatrix[currentLocation][0];
      s.objs[v] = routeDistance;
    }
  }

  [[nodiscard]] int getDimension() const override { return numNodes - 1; }
  [[nodiscard]] int getNumObjectives() const override { return numVehicles; }
};

REGISTER_RKO_PROBLEM(VrpFairnessProblem)
