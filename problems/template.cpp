#include <string>

#include "rkolib/core/problem.hpp"

class TemplateProblem : public rkolib::core::IProblem {
private:
  int nObj = 1; // number of objectives
  int n = 0;    // number of variables for decoder

public:
  TemplateProblem() = default;
  ~TemplateProblem() override = default;

  void load(const std::string &nomeArquivo) override {
    (void)nomeArquivo;
    // Define the loader code
  }

  void decode(rkolib::core::TSol &s) const override {
    (void)s;
    // Define the decoder code
    // s.rk has size n, and s.rk[i] is the value of the i-th random key
    // You need to set s.objs[j] to the value of the j-th objective
  }

  [[nodiscard]] int getDimension() const override { return n; }
  [[nodiscard]] int getNumObjectives() const override { return nObj; }
};

REGISTER_RKO_PROBLEM(TemplateProblem)
