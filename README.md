# RKO - Random-Key Optimizer (Modern C++20 HPC Plugin Architecture)

This is the modernized **C++20 HPC** implementation of the **RKO (Random-Key Optimizer) framework**.

The framework is engineered around a **Dynamic Plugin Architecture** that completely decouples the continuous optimization engine in $[0, 1)^n$ from problem-specific logic. Users no longer need to recompile the core solver to test new combinatorial optimization problems; they compile their problem as a shared library (`.so` or `.dll`) and load it dynamically at runtime.

![RKO_pipeline](https://github.com/user-attachments/assets/bb26650b-b5f0-4fc7-9cb1-55f5ca8b6132)

> **Full Documentation**: Browse the [MkDocs site](docs/index.md) ([Algorithms & Control](docs/algorithms.md), [Metaheuristics Catalog](docs/metaheuristics.md), [API Reference](docs/reference.md)) or the complete [LaTeX Technical Manual](docs/rko_solver_manual.tex).

---

## References

When using this framework in academic studies, please cite:

[1] Chaves, A.A., Resende, M.G.C., Schuetz, M.J.A., Brubaker, J.K., Katzgraber, H.G., Arruda, E.F., Silva, R.M.A.
*A Random-Key Optimizer for Combinatorial Optimization*. Journal of Heuristics, v. 31, n. 4, p. 32, 2025.

**DOI:** [https://doi.org/10.1007/s10732-025-09568-z](https://doi.org/10.1007/s10732-025-09568-z)  
**Technical Report:** [https://doi.org/10.48550/arXiv.2411.04293](https://doi.org/10.48550/arXiv.2411.04293)

---

## Architectural Scope

The framework is split into two independent binaries:

1. **The Core Engine (`rkosolver` + `librkolib.a`)**: Manages OpenMP multi-threading, **15 registered metaheuristics** (14 active search/hybridization metaheuristics plus `MultiStart`), online Q-Learning parameter control with M/D/A adjacent topology and Q-Table persistence, multi-objective scalarization strategies with anti-drift re-scalarization, deterministic time-gated Nelder-Mead local search, and a thread-safe elite solution pool.
2. **The Problem Plugins (`.so` / `.dll`)**: Independent shared libraries loaded via `dlopen`/`dlsym` (`std::bit_cast`) or `LoadLibrary`/`GetProcAddress` that implement the `rkolib::core::IProblem` interface.

### Key Features
- **15 Registered Metaheuristics (`RKO v3`)**: `SA`, `ILS`, `EILS`, `VNS`, `GRASP`, `ALNS`, `TS`, `BRKGA`, `BRKGA-CS`, `PSO`, `GA`, `DE`, `ACO` ($\text{ACO}_{\mathbb{R}}$), `IPR`, and `MultiStart`.
- **Online Q-Learning Parameter Control (`control_mode: 1`)**: $O(|\mathcal{S}| \cdot m)$ M/D/A adjacent topology, capped relative improvement (`ComputeDelta`, $\delta_{\max} = 0.1$), exploration floor ($\varepsilon_{\min} = 0.1$, `0.05` in `ACO`), conditional `UpdateMaxQ`, and thread-safe Q-Table persistence (`results/QTable_<method>.txt`).
- **4-Neighborhood `RVND` & Deterministic Time-Gated `NelderMeadSearch`**: `RVND` explores `SwapLS` ($O(20n)$), `InvertLS`, `FareyLS`, and `ChaosLS` (20-exploration cap), while `NelderMeadSearch` (`it <= n && ev < n`) triggers deterministically across all 13 search metaheuristics via `tau_min_nm` and `tau_max_nm`.
- **Implicit Path-Relinking (`IPR`)**: Contiguous block partitioning with 6 strategies (`kOneWay`, `kBackForth`, `kMixed`, `kGrapr`, `kTruncated`, `kExternal`) controlled online by an 18-state Q-Learning agent.
- **Multi-Objective Optimization & Anti-Drift Sync**: Native support for `Tchebycheff`, `WeightedSum`, Ideal/Nadir-normalized `Gini_Coefficient`, and `Lexicographic_MinMax` scalarizers, dynamic or fixed reference points (`ideal_point`, `nadir_point`, `fixed_ideal_point`, `fixed_nadir_point`), and automatic `rescalarizePool`.
- **Three Elite Pool Diversity Policies (`poolUpdateMethod`)**: Tactical Cosine Similarity (`0`), NSGA-II Pareto Ranking & Crowding Distance (`1`), and Spatial Frontier Niche Geometry (`2`).
- **Modern C++20 HPC Engineering**: Clean `SolverConfig` / `SolverState` separation, header-only `rkolib::core::RkoSolverException` hierarchy, Parameter Objects (`RunResultSummary`, `QlCosineSchedule`, `SaConfig`, `LnsConfig`, etc.), `<ranges>`, `std::span`, `std::string_view`, `std::filesystem::path`, `std::bit_cast`, `[[nodiscard]]`, and zero compiler warnings under `-Wall -Wextra`.

---

## Building the Project

The project uses **CMake** for the core engine and a **Makefile** for rapid plugin compilation.

### 1. Build the Core Solver
From the repository root:
```bash
make build
```
This creates `build/`, resolves dependencies (`yaml-cpp`, `CLI11`), and builds `build/bin/rkosolver` and `build/plugins/kpproblem.so`.

### 2. Build a Problem Plugin
To compile a problem plugin without recompiling the core:
```bash
make plugin PROB=tourist
# Other bundled examples: template, tsp, vcover, vrp
make plugin PROB=tsp
```
Compiled plugins are saved to `build/plugins/`.

---

## Running the Algorithm

Execute the solver from the repository root via CLI:

```bash
./build/bin/rkosolver -i ./instances/tourist-1/I1.txt -c ./config/yaml/config.yaml -t 10 -p ./build/plugins/tourist.so
```

**CLI Arguments:**
- `-i`, `--instance`: Path to the problem instance file.
- `-t`, `--time`: Maximum execution time in seconds (`MAXTIME`).
- `-c`, `--config`: Path to the YAML configuration file (default: `config/yaml/config.yaml`).
- `-p`, `--plugin`: Path to the compiled problem shared library (`.so` or `.dll`).

*Results (`Results_RKO.csv`, `Results_MO_RKO.csv`, `Solutions_RKO.txt`, `Pool_Solutions_RKO.txt`, `Convergence_Log.csv`, and `QTable_<method>.txt`) are automatically exported to `results/`.*

---

## Configuration (`config/yaml/config.yaml`)

```yaml
# Selected Metaheuristics (Each runs in a dedicated OpenMP thread)
metaheuristics:
  - SA
  - ILS
  - VNS
  - BRKGA
  - BRKGA-CS
  - PSO
  - GA
  - ALNS
  - GRASP
  - IPR
  - DE
  - TS
  - ACO
  - EILS

# General Execution Settings
execution_settings:
  max_runs: 10         # Maximum number of runs
  debug_mode: 0        # 0: File Output (CSV/TXT), 1: Terminal Debug Output
  control_mode: 1      # 0: Offline Tuning, 1: Online Control (Q-Learning)

# Search Parameters
search_parameters:
  local_search_strategy: 1  # 1: First Improvement, 2: Best Improvement
  restart_threshold: 1      # Fraction of max time to trigger restart
  elite_pool_size: 10       # Base elite pool size (2x for multi-objective)
  tau_min_nm: 0.005         # Minimum fraction of MAXTIME between Nelder-Mead calls
  tau_max_nm: 0.20          # Maximum fraction of MAXTIME without a Nelder-Mead call

# Multi-Objective Scalarization:
# "Tchebycheff", "WeightedSum", "Gini_Coefficient", or "Lexicographic_MinMax"
scalarization: "Gini_Coefficient"

# Decay factor for Lexicographic_MinMax (default: 0.05)
# lexicographic_decay: 0.05

# Default weights
default_weights: [0.50, 0.50]

# Optional A Priori Reference Points (calculated dynamically if omitted)
# ideal_point: [-110.0, 40.0]
# nadir_point: [0.0, 100.0]

# Freeze ideal / nadir points during search (true/false)
fixed_ideal_point: false
fixed_nadir_point: false

# Pool Update Strategy:
# 0 = Cosine Similarity Diversity, 1 = NSGA-II, 2 = Spatial Frontier Niche Geometry
poolUpdateMethod: 0
```

---

## Creating a New Problem Plugin

1. Create a `.cpp` file in `problems/` (e.g., `myproblem.cpp`).
2. Include `rkolib/core/problem.hpp` (which also provides `rkolib::core::ProblemIoException`), inherit from `rkolib::core::IProblem`, and export the factory via `REGISTER_RKO_PROBLEM`:

```cpp
#include <fstream>
#include <string>

#include "rkolib/core/problem.hpp"

class MyProblem : public rkolib::core::IProblem {
private:
  int n_ = 0;

public:
  MyProblem() = default;
  ~MyProblem() override = default;

  void load(const std::string &filename) override {
    std::ifstream file(filename);
    if (!file.is_open()) {
      throw rkolib::core::ProblemIoException("File not found: " + filename);
    }
    file >> n_;
  }

  void decode(rkolib::core::TSol &sol) const override {
    // Transform random-key vector sol.rk into a feasible solution
    // Populate sol.objs following canonical minimization convention
  }

  [[nodiscard]] int getDimension() const override { return n_; }
  [[nodiscard]] int getNumObjectives() const override { return 2; }
};

REGISTER_RKO_PROBLEM(MyProblem)
```

3. Build and run:
```bash
make plugin PROB=myproblem
./build/bin/rkosolver -i ./instances/myproblem/inst1.txt -c ./config/yaml/config.yaml -t 10 -p ./build/plugins/myproblem.so
```

---

## OpenMP Parallel Execution & Synchronization

Each selected metaheuristic runs in its own OpenMP thread using 64-byte cache-line-aligned `PaddedRng` generators (with prime-strided seeds) to avoid false sharing, cooperating through `#pragma omp critical(pool_lock)`, `#pragma omp critical(scalarization_lock)`, and `#pragma omp critical(qtable_io_lock)`.
