#include <fstream>
#include <iostream>
#include <string>
#include <utility>
#include <vector>

#include "rkolib/core/problem.hpp"

class VertexCoverProblem : public rkolib::core::IProblem {
private:
  int nVertices = 0;
  int nEdges = 0;
  std::vector<std::pair<int, int>> edges;

public:
  VertexCoverProblem() = default;
  ~VertexCoverProblem() override = default;

  void load(const std::string &name) override {
    std::ifstream file(name);
    if (!file.is_open()) {
      throw rkolib::core::ProblemIoException("Arquivo nao encontrado: " + name);
    }

    if (!(file >> nVertices >> nEdges)) {
      throw rkolib::core::ProblemIoException(
          "Erro ao ler cabecalho da instancia.");
    }

    edges.reserve(nEdges);
    int u = 0;
    int v = 0;
    for (int i = 0; i < nEdges; ++i) {
      if (file >> u >> v) {
        edges.emplace_back(u, v);
      }
    }

    std::cout << "[DEBUG] VC Loaded: V=" << nVertices << ", E=" << nEdges
              << std::endl;
  }

  void decode(rkolib::core::TSol &s) const override {
    if (s.objs.size() != 1) {
      s.objs.assign(1, 0.0);
    } else {
      s.objs[0] = 0.0;
    }

    int selectedCount = 0;
    std::vector<bool> inCover(nVertices, false);

    for (int i = 0; i < nVertices; ++i) {
      if (s.rk[i] > 0.5) {
        inCover[i] = true;
        selectedCount++;
      }
    }

    int uncoveredEdges = 0;
    for (const auto &[u, v] : edges) {
      if (!inCover[u] && !inCover[v]) {
        uncoveredEdges++;
      }
    }

    const double penalty = static_cast<double>(uncoveredEdges) * (nVertices + 1);
    s.objs[0] = static_cast<double>(selectedCount) + penalty;
    s.ofv = s.objs[0];
  }

  [[nodiscard]] int getDimension() const override { return nVertices; }
  [[nodiscard]] int getNumObjectives() const override { return 1; }
};

REGISTER_RKO_PROBLEM(VertexCoverProblem)
