# RKO - Random-Key Optimizer

Welcome to the documentation for the modernized C++20 implementation of the **RKO framework**.

This framework is built around a **Dynamic Plugin Architecture** that decouples the core optimization engine in $[0, 1)^n$ from problem-specific logic. Users no longer need to recompile the solver to test new combinatorial optimization problems; they compile their problem as a shared library (`.so` or `.dll`) and load it at runtime.

![RKO_pipeline](https://github.com/user-attachments/assets/bb26650b-b5f0-4fc7-9cb1-55f5ca8b6132)

---

## Architectural Scope

The framework is split into two major components:

1. **The Core Engine (`rkosolver`)**: Manages OpenMP multi-threading (supporting multiple independent copies per MH via `- EILS 3` / `- EDA: 2`), **17 registered metaheuristics** (16 active search/hybridization metaheuristics plus `MultiStart`), online Q-Learning parameter control with M/D/A adjacent topology and per-copy Q-Table persistence, multi-objective scalarization strategies with anti-drift re-scalarization, deterministic time-gated Nelder-Mead local search, `xoshiro256++` cache-aligned RNGs, and a thread-safe elite solution pool.
2. **The Problem Plugins (`.so` / `.dll`)**: Independent shared libraries that implement the `IProblem` interface (Decoder and IO).

```mermaid
flowchart LR
    CLI["CLI11 + YAML\n(config.yaml, param-*.yaml)"] --> Solver["RkoSolver\n(Central Orchestrator)"]
    Solver --> Threads["OpenMP Search Threads\n17 Registered MHs + RVND / NM\nOnline Q-Learning (Multi-Copy)"]
    Solver --> Context["SolverContext (Singleton)\nElite Pool (SOLVER_POOL)\n64B Xoshiro256pp PaddedRng"]
    Threads <-->|"pool_lock"| Context
    Threads --> Eval["decodeSolution() + IScalarizer\n(Tchebycheff | WeightedSum | Gini | Lexicographic_MinMax)"]
    Context -->|"rescalarizePool()"| Eval
    Eval <-->|"dlopen / dlsym"| Plugin["Dynamic Problem Plugin (.so / .dll)\nIProblem::load() & IProblem::decode()"]
```

### Key Features
- **17 Registered Metaheuristics (`RKO v3b`)**: `SA`, `ILS`, `EILS`, `AILS-II`, `VNS`, `GRASP`, `ALNS`, `TS`, `BRKGA`, `BRKGA-CS`, `PSO`, `GA`, `DE`, `ACO`, `EDA`, `IPR`, and `MultiStart` (see [Metaheuristics Catalog](metaheuristics.md)).
- **Multi-Copy Parallel Execution (`config.yaml`)**: Launch multiple independent threads of any metaheuristic (with distinct `SplitMix64`-seeded `xoshiro256++` streams cooperating via the elite pool) using `- EILS 3`, `- EDA: 2`, or repeated entries.
- **Online Q-Learning Parameter Control (`control_mode: 1`)**: Reinforcement learning engine using $O(|\mathcal{S}| \cdot m)$ adjacent M/D/A action topology, **universal binary reward** $R \in \{0, 1\}$, capped relative improvement (`ComputeDelta`, $\delta_{\max} = 0.1$), uniform exploration floor ($\varepsilon_{\min} = 0.1$), floating-point cycle duration (`double cycleTime`), and conditional per-copy Q-Table persistence (`qtable_load: 0`, `qtable_save: 1` by default).
- **Shortened Final Cycles & Global `steady_clock` Deadline**: Cycles run for $T_c = \min\{r \cdot T_{\max}, T_{\max} - \text{elapsed}\}$, and `SOLVER_SHOULD_STOP` checks both the cooperative stop flag and the global cycle deadline inside all local searches and `NelderMeadSearch`.
- **4-Neighborhood `RVND`, Geometric `Blending` & Time-Gated `NelderMeadSearch`**: `RVND` explores `SwapLS` ($M = \min\{n(n-1)/2, 20n\}$), `InvertLS`, `FareyLS`, and `ChaosLS` (Kent + Lorenz $S_L=12$ + guarded logistic map, quadratic inertia, attraction, and Cauchy sparse escape over $18n$ moves) with a 20-exploration cap; `Blending` uses geometric skip ($\mu=0.01$) + 64-bit bit-packed draws ($\rho=0.5$); `NelderMeadSearch` (`it <= n && ev < n`) is triggered across all **15 search metaheuristics** via `tau_min_nm` and `tau_max_nm`.
- **Implicit Path-Relinking (`IPR`) with 6 Strategies**: Contiguous block coverage ($\lceil \alpha_b n \rceil$) supporting `One-way`, `Back-and-Forth`, `Mixed`, `GRAPR`, `Truncated`, and `External` trajectories, YAML-configurable and tuned online by an 18-state Q-Learning controller.
- **Multi-Objective Optimization & Anti-Drift Sync**: Native support for single- and multi-objective problems with `Tchebycheff`, `WeightedSum`, Ideal/Nadir-normalized `Gini_Coefficient`, and `Lexicographic_MinMax` scalarizers, plus automatic pool re-scalarization whenever reference points shift.
- **Lock-Free Elite Pool Filter & Three Diversity Policies (`poolUpdateMethod`)**: Lock-free atomic pre-filtering (`worstPoolOfv_`) for single-objective / Policy `0` before `pool_lock`, Bottom-Half Rank + Min-Max Cosine Similarity replacement (`0`), NSGA-II non-dominated sorting & crowding distance (`1`), and Spatial Frontier Niche Geometry (`2`).
- **Modern C++20 HPC Engineering & Exception Safety**: Modular `SolverConfig`/`SolverState` separation, header-only `rkolib::core::RkoSolverException` hierarchy, `std::bit_cast` symbol loading, `<ranges>`, `std::span`, `std::string_view`, `std::filesystem::path`, `[[nodiscard]]`, and zero compiler warnings under `-Wall -Wextra`.

---

## Getting Started

### Building the Core Solver

The project uses **CMake** for the core engine and a **Makefile** for rapid plugin development.

From the repository root, run:
```bash
make build
```
This creates the `build/` directory, resolves dependencies (`yaml-cpp`, `CLI11`), and compiles the `rkosolver` binary in `build/bin/rkosolver`.

### Building a Problem Plugin

To compile a problem plugin (e.g., Tourist, Knapsack Problem, or TSP) without recompiling the core:
```bash
make plugin PROB=tourist
# Or for the Knapsack Problem:
make plugin PROB=kpproblem
```
Compiled plugins are saved to `build/plugins/`.

---

## Running the Algorithm

The solver is executed from the project root via CLI, providing the instance file, configuration file, maximum execution time, and compiled plugin path.

**Linux Example:**
```bash
./build/bin/rkosolver -i ./instances/tourist-1/I1.txt -c ./config/yaml/config.yaml -t 10 -p ./build/plugins/tourist.so
```

**CLI Arguments:**
- `-i`, `--instance`: Path to the problem instance file.
- `-t`, `--time`: Maximum execution time in seconds (`MAXTIME`).
- `-c`, `--config`: Path to the YAML configuration file (defaults to `config/yaml/config.yaml`).
- `-p`, `--plugin`: Path to the problem dynamic library (`.so` or `.dll`).
- `-s`, `--seed`: Optional deterministic base random seed (`0` = system clock; overrides `execution_settings.seed` in YAML).

### Generated Output Files (`results/`)

Default configuration (`config/yaml/param-*.yaml`) and output paths (`results/`) are resolved relative to the project root:

| File | Description |
| :--- | :--- |
| `results/Results_RKO.csv` | Aggregated single-objective run statistics (best/mean OFV, runtime, discovery time). |
| `results/Results_MO_RKO.csv` | Aggregated multi-objective run statistics (scalarized OFV, raw objective vectors, runtime). |
| `results/Solutions_RKO.txt` | Detailed record of the global best solution, originating MH, raw `objs`, and random-key vector `rk`. |
| `results/Pool_Solutions_RKO.txt` | Full elite pool dump (`OFV`, originating `MH`, relative `Best time`, `Objs`, `RK`). |
| `results/Convergence_Log.csv` | Timestamped incumbent improvement trajectory across runs. |
| `results/QTable_<method>.txt` (or `QTable_<method>_<k>.txt`) | Persisted Q-Table per metaheuristic (or per copy `k` when multiple copies of the same MH run in parallel) when `control_mode: 1` and `qtable_save: 1`; `qtable_load: 1` falls back automatically to `QTable_<method>.txt` if per-copy files do not exist yet and validates parameter grids within $10^{-9}$. |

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
  - EDA
  - AILS-II
  # Multi-copy examples:
  # - EILS 3    (3 independent threads of EILS)
  # - EDA: 2    (2 independent threads of EDA)

# General Execution Settings
execution_settings:
  max_runs: 10         # Maximum number of runs
  debug_mode: 0        # 0: File Output (CSV/TXT), 1: Terminal Debug Output
  control_mode: 1      # 0: Offline Tuning, 1: Online Control (Q-Learning)
  seed: 0              # 0: System clock; >0: Deterministic reproducible base seed
  qtable_load: 0       # 0: Clean Q-Table (independent runs); 1: Load saved Q-Table
  qtable_save: 1       # 0: Do not save; 1: Save Q-Table at end of cycle

# Search Parameters
search_parameters:
  local_search_strategy: 1  # 1: First Improvement, 2: Best Improvement
  restart_threshold: 1      # Fraction of max time to trigger restart
  elite_pool_size: 10       # Base size of the elite solution pool (2x for multi-objective)
  tau_min_nm: 0.005         # Minimum fraction of MAXTIME between Nelder-Mead calls
  tau_max_nm: 0.20          # Maximum fraction of MAXTIME without a Nelder-Mead call

# Multi-Objective Scalarization:
# "Tchebycheff", "WeightedSum", "Gini_Coefficient", or "Lexicographic_MinMax"
scalarization: "Gini_Coefficient"

# Decay factor for Lexicographic_MinMax (default: 0.05)
# lexicographic_decay: 0.05

# Default objective weights
default_weights: [0.50, 0.50]

# Optional A Priori Reference Points (calculated dynamically if omitted)
# ideal_point: [-110.0, 40.0]
# nadir_point: [0.0, 100.0]

# Freeze ideal / nadir points during search (true/false)
fixed_ideal_point: false
fixed_nadir_point: false

# Pool Update Strategy:
# 0 = Standard (Cosine Similarity Diversity), 1 = NSGA-II, 2 = Spatial Frontier Niche Geometry
poolUpdateMethod: 0
```

!!! tip "Parameter Ordering for Online Control"
    When using `control_mode: 1`, candidate lists in `config/yaml/param-online.yaml` should be sorted in **ascending order** so that Q-Learning Decrease (`D`) and Increase (`A`) actions correspond to true parameter decrements and increments.

---

## Creating a New Problem Plugin

To solve a new problem, implement the `rkolib::core::IProblem` interface:

1. Create a `.cpp` file in `problems/` (e.g., `myproblem.cpp`).
2. Include `rkolib/core/problem.hpp` and implement `load()`, `decode(TSol &sol) const`, `getDimension()`, and `getNumObjectives()`:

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
        // Store raw objective values in sol.objs (canonical minimization convention)
    }

    [[nodiscard]] int getDimension() const override { return n_; }
    [[nodiscard]] int getNumObjectives() const override { return 2; }
};

// Export plugin factory functions via C linkage
REGISTER_RKO_PROBLEM(MyProblem)
```

3. Build and run your plugin:
```bash
make plugin PROB=myproblem
./build/bin/rkosolver -i ./instances/myproblem/inst1.txt -c ./config/yaml/config.yaml -t 10 -p ./build/plugins/myproblem.so
```

---

## Parallel Execution & Synchronization

- **OpenMP Thread Allocation**: Each selected metaheuristic executes independently in its own OpenMP thread alongside a dedicated reference-point and time-monitoring thread.
- **False-Sharing Protection (`PaddedRng`)**: Per-thread `Xoshiro256pp` engines (32-byte state, `SplitMix64`-seeded with `baseSeed + 1 + tid`) fit inside a single 64-byte cache line (`alignas(64)`, `sizeof(PaddedRng) == 64`) in `SolverContext` to prevent L1/L2 cache contention.
- **Dedicated Acyclic Critical Sections**:
  - `#pragma omp critical(pool_lock)` protects all reads/writes to `SOLVER_POOL` (`CreatePoolSolutions`, `UpdatePoolSolutions`, `NelderMeadSearch`, `IPR`, and `rescalarizePool`).
  - `#pragma omp critical(scalarization_lock)` protects dynamic updates to `idealPoint_`, `nadirPoint_`, and scalarizer invocations inside `decodeSolution`.
  - `#pragma omp critical(qtable_io_lock)` serializes `SaveQTable` and `LoadQTable` file access.

For deep dives into Q-Learning, Nelder-Mead/`RVND`, `IPR`, scalarization mathematics, and all 17 metaheuristics, see [Algorithms & Control](algorithms.md), [Metaheuristics Catalog](metaheuristics.md), the [LaTeX Technical Manual (PT-BR)](rko_solver_manual.tex), and the [RKO-Multi-3.0 Academic Documentation (EN)](rko_multi_3_0_documentation.tex).

---

## References

When using this framework in academic studies, please cite:

> [1] Chaves, A.A., Resende, M.G.C., Schuetz, M.J.A., Brubaker, J.K., Katzgraber, H.G., Arruda, E.F., Silva, R.M.A.
> *A Random-Key Optimizer for Combinatorial Optimization*. Journal of Heuristics, v. 31, n. 4, p. 32, 2025.

**DOI:** <a href="https://doi.org/10.1007/s10732-025-09568-z" target="_blank">https://doi.org/10.1007/s10732-025-09568-z</a>  
**Technical Report:** <a href="https://doi.org/10.48550/arXiv.2411.04293" target="_blank">https://doi.org/10.48550/arXiv.2411.04293</a>
