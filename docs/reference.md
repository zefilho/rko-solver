# API & Component Reference (`rkolib`)

This document provides a technical reference for the core classes, configuration/state structs, HPC exception hierarchy, plugin interfaces, scalarizers, Q-Learning routines, IO utilities, and all 17 metaheuristics implemented in **RKOSolver** (`rkolib`).

---

## 1. Core Architecture

### `rkolib::SolverConfig`, `rkolib::SolverState` & `rkolib::RkoSolver`
*Header: [`include/rkolib/core/solver.hpp`](https://github.com/zefilho/rko-solver/blob/main/include/rkolib/core/solver.hpp)*

`RkoSolver` is the central orchestrator responsible for CLI parsing, YAML configuration loading, dynamic plugin loading (`std::bit_cast` over `dlsym`/`GetProcAddress`), reference point synchronization, parallel OpenMP execution, and statistical output. Its internal fields are cleanly separated into immutable configuration (`SolverConfig`) and mutable runtime state (`SolverState`):

```cpp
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
```

#### Key Public Methods (`RkoSolver`)
```cpp
// Parses CLI flags (-i/--instance, -c/--config, -t/--time, -p/--plugin, -s/--seed)
void parseArguments(int argc, char *argv[]);

// Loads configuration parameters from a YAML file (throws ConfigurationException)
void loadConfiguration(const std::string &configFile = "");

// Executes all MAXRUNS optimization runs
void run();

// Decodes a random-key solution using the active problem plugin and scalarizer
void decodeSolution(core::TSol &sol, const std::vector<double> &lambda = {});

// Thread-safe accessors marked [[nodiscard]]
[[nodiscard]] core::TSol getBestSolution() const;
[[nodiscard]] const core::TRunData &getRunData() const;
[[nodiscard]] double getBestObjective() const;
[[nodiscard]] double getAverageObjective() const;
[[nodiscard]] int getProblemDimension() const;
[[nodiscard]] int getNumObjectives() const;
[[nodiscard]] const std::vector<double> &getIdealPoint() const;
[[nodiscard]] const std::vector<double> &getNadirPoint() const;
```

---

### `rkolib::core::SolverContext`
*Header: [`include/rkolib/core/context.hpp`](https://github.com/zefilho/rko-solver/blob/main/include/rkolib/core/context.hpp)*

Thread-safe Singleton managing shared solver state across OpenMP threads: the elite solution pool (`SOLVER_POOL`), 64-byte cache-line-aligned per-thread RNGs (`PaddedRng` / `SOLVER_RNG`), run start timestamps, anti-drift pool re-scalarization, and cooperative stop flags (`SOLVER_SHOULD_STOP`).

#### Key Public Methods
```cpp
static SolverContext &instance();

// Elite Solution Pool Access, Lock-Free Atomics & Re-Scalarization
std::vector<TSol> &getPool();
[[nodiscard]] const std::vector<TSol> &getPool() const;
void refreshPoolAtomics(size_t targetCapacity);
[[nodiscard]] bool isPoolFull() const;
[[nodiscard]] double getWorstPoolOfv() const;
void initializePool(size_t size);
void clearPool();
void sortPool(); // Uses std::ranges::sort(pool_, {}, &TSol::ofv) + refreshPoolAtomics
void rescalarizePool(IScalarizer &scalarizer,
                     const std::vector<double> &lambda,
                     const std::vector<double> &idealPoint,
                     const std::vector<double> &nadirPoint);
[[nodiscard]] TSol getBestSolution() const; // Throws PoolException if empty

// Run & Cycle Budget Timing (steady_clock)
void setRunStartTime(double t);
[[nodiscard]] double getRunStartTime() const;
void setCycleBudget(double cycle_start_sec, double cycle_duration_sec);
void clearCycleBudget();
[[nodiscard]] double getCycleDuration() const;
[[nodiscard]] double getCycleDeadline() const;

// OpenMP Synchronization & Stop Control (checks stop flag AND global cycleDeadline_)
void signalStop();
[[nodiscard]] bool shouldStop() const;
void resetStopFlag();

// Thread-Safe Cache-Aligned Random Number Generator (Xoshiro256pp, SplitMix64 seeds, 64B)
// Header: include/rkolib/core/rng.hpp (satisfies std::uniform_random_bit_generator)
Xoshiro256pp &getRng();
void setSeed(unsigned int baseSeed, int min_threads = 32); // seed_tid = baseSeed + 1 + tid

// Multi-Copy Thread Layout (for per-copy QTable_<MH>_<k>.txt persistence)
struct ThreadCopyInfo { int copy_index = 1; int copy_total = 1; };
void setThreadCopyLayout(std::vector<ThreadCopyInfo> layout);
[[nodiscard]] ThreadCopyInfo getCurrentThreadCopyInfo() const noexcept;

// Inline helper in rkolib::core
[[nodiscard]] inline double GetEffectiveCycleTime(const TRunData &runData);
```

---

## 2. HPC Exception Hierarchy

*Header: [`include/rkolib/core/exceptions.hpp`](https://github.com/zefilho/rko-solver/blob/main/include/rkolib/core/exceptions.hpp)* *(header-only, automatically included by `problem.hpp`)*

All library and plugin exceptions inherit from `rkolib::core::RkoSolverException` (derived from `std::runtime_error`), allowing dynamic plugins to throw typed errors without linking against `librkolib.a`:

| Exception Class | Purpose |
| :--- | :--- |
| **`RkoSolverException`** | Base exception for all RKOSolver errors. |
| **`ConfigurationException`** | Invalid YAML syntax, missing instance path, or zero active metaheuristics. |
| **`PluginException`** | Dynamic library loading (`dlopen`/`LoadLibrary`) or factory symbol lookup failure. |
| **`ProblemIoException`** | Missing instance file or malformed instance header/data inside problem plugins. |
| **`PoolException`** | Invalid elite pool access (e.g., `getBestSolution()` on an empty pool). |

---

## 3. Problem Plugin Interface

### `rkolib::core::IProblem`
*Header: [`include/rkolib/core/problem.hpp`](https://github.com/zefilho/rko-solver/blob/main/include/rkolib/core/problem.hpp)*

Abstract base interface implemented by all dynamically loaded problem plugins.

```cpp
namespace rkolib::core {
class IProblem {
public:
  virtual ~IProblem() = default;

  // Loads instance data from file (throw ProblemIoException on IO/parse failure)
  virtual void load(const std::string &filename) = 0;

  // Transforms random-key vector (sol.rk) into a solution and populates sol.objs
  virtual void decode(TSol &sol) const = 0;

  // Returns number of random keys required by the decoder
  virtual int getDimension() const = 0;

  // Returns number of target objectives (1 = Single-Objective, >1 = Multi-Objective)
  virtual int getNumObjectives() const = 0;

  // Sets debug mode (0: silent, 1: detailed terminal output)
  virtual void setDebugMode(int debug) { (void)debug; }
};
}
```

### Plugin Registration Macro: `REGISTER_RKO_PROBLEM`
Exports `create_problem` and `destroy_problem` with C linkage for `dlopen`/`dlsym`:

```cpp
#define REGISTER_RKO_PROBLEM(ProblemClass) \
  extern "C" { \
    EXPORT_PLUGIN rkolib::core::IProblem *create_problem() { \
      return std::make_unique<ProblemClass>().release(); \
    } \
    EXPORT_PLUGIN void destroy_problem(rkolib::core::IProblem *p) { \
      const std::unique_ptr<rkolib::core::IProblem> deleter(p); \
    } \
  }
```

---

## 4. Data Structures

### `rkolib::core::TSol` & `rkolib::core::TRunData`
*Header: [`include/rkolib/core/data.hpp`](https://github.com/zefilho/rko-solver/blob/main/include/rkolib/core/data.hpp)*

```cpp
struct TSol {
  std::vector<double> rk;                               // Random-key vector in [0, 1)
  double ofv = std::numeric_limits<double>::infinity(); // Scalarized Objective Function Value
  double best_time = 0.0;                               // Relative time (s) when discovered
  std::string nameMH;                                   // Metaheuristic that found this solution
  std::vector<double> objs;                             // Raw objective values vector
  TSol() = default;
};

struct TRunData {
  int strategy = 1;          // Local search strategy (1 = First Improvement, 2 = Best Improvement)
  int control = 0;           // Parameter control mode (0 = Offline Tuning, 1 = Online Q-Learning)
  int MAXTIME = 1;           // Maximum execution time in seconds
  int MAXRUNS = 1;           // Maximum number of independent runs
  int debug = 0;             // Debug output level (0 = File output, 1 = Terminal logs)
  float restart = 1.0f;      // Cycle fraction r of MAXTIME (1.0 = single cycle)
  int sizePool = 10;         // Base elite solution pool size (doubled when M > 1)
  int poolUpdateMethod = 0;  // Pool policy (0 = Cosine Diversity, 1 = NSGA-II, 2 = Spatial Niche Geometry)
  float tauMinNM = 0.005f;   // Minimum fraction of MAXTIME between Nelder-Mead calls
  float tauMaxNM = 0.20f;    // Maximum fraction of MAXTIME without a Nelder-Mead call
  unsigned int seed = 0;     // 0 = clock; >0 = deterministic base seed
  int qtableLoad = 0;        // 1 = load saved Q-Table on startup (default 0)
  int qtableSave = 1;        // 1 = save Q-Table at end of cycle (default 1)
};
```

---

## 5. Multi-Objective Scalarizers

### `rkolib::core::IScalarizer`
*Header: [`include/rkolib/core/scalarizer.hpp`](https://github.com/zefilho/rko-solver/blob/main/include/rkolib/core/scalarizer.hpp)*

```cpp
class IScalarizer {
public:
  virtual ~IScalarizer() = default;
  [[nodiscard]] virtual double scalarize(const TSol &s,
                                         const std::vector<double> &lambda,
                                         const std::vector<double> &idealPoint,
                                         const std::vector<double> &nadirPoint) = 0;
  [[nodiscard]] virtual std::string getName() const = 0;
};
```

### Implementations

| Class | Config Key (`scalarization`) | Formula |
| :--- | :--- | :--- |
| **`NormalizedWeightedTchebycheff`** | `"Tchebycheff"` | $\max_k d_k + 10^{-4} \sum_k \frac{\max(0, f_k(x) - z^*_k)}{z^{\text{nad}}_k - z^*_k}$ |
| **`WeightedSumScalarizer`** | `"WeightedSum"` | $\sum_k w_k \cdot f_k(x)$ |
| **`GiniScalarizer`** | `"Gini_Coefficient"` | $\bar{d} \cdot (1 + G(d)) = \bar{d} + \frac{1}{2 M^2} \sum_i \sum_j \|d_i - d_j\|$ over normalized regrets $d_k \ge 0$ |
| **`LexicographicMinMaxScalarizer`** | `"Lexicographic_MinMax"` | $\sum_{r=0}^{M-1} \gamma^{r} d_{(r)} + \frac{10^{-6}}{M}\sum_{r=1}^{M-1} d_{(r)}$ with sorted $d_{(0)} \ge \dots \ge d_{(M-1)}$ |

---

## 6. Q-Learning Control Engine

*Header: [`include/rkolib/core/qlearning.hpp`](https://github.com/zefilho/rko-solver/blob/main/include/rkolib/core/qlearning.hpp)*  
*Implementation: [`src/core/qlearning.cpp`](https://github.com/zefilho/rko-solver/blob/main/src/core/qlearning.cpp)*

```cpp
namespace rkolib::core {

struct QlCosineSchedule {
  int ti = 1;
  int restart_epsilon = 1;
  float epsilon_max = 1.0f;
  float epsilon_min = 0.1f;
  double epsilon = 0.95;
  double lf = 0.0;
  double df = 0.8;
};

void CreateStates(const std::vector<std::vector<double>> &parameters,
                  int &numStates, int numPar, std::vector<TState> &S);

[[nodiscard]] int ChooseAction(const std::vector<TState> &S, int st,
                               double epsilon);

[[nodiscard]] double ComputeDelta(double oldBest, double newBest,
                                  double delta_max = 0.1);

// Improvement-based epsilon decay with floor epsilon_min (default 0.1) and safe double cycleTime
void SetQLParameter(double &epsilon, double &lf, double &df, double cycleTime,
                    float currentTime, float delta, double epsilon_min = 0.1);

// Cosine annealing with warm restarts (uses std::numbers::pi and QlCosineSchedule)
void SetQLParameter(float current_time, int max_time,
                    QlCosineSchedule &schedule);

void UpdateMaxQ(std::vector<TState> &S, int st);

void UpdateQValue(std::vector<TState> &S, int &st, int at,
                  double R, double lf, double df);

// Thread-safe Q-Table persistence (results/QTable_<method>.txt)
bool SaveQTable(const std::vector<TState> &S, int st, std::string_view method,
                const std::filesystem::path &out_dir = "results");
bool LoadQTable(std::vector<TState> &S, std::string_view method,
                const std::filesystem::path &out_dir = "results");

void PrintPolicy(const std::vector<TState> &S, int st);

} // namespace rkolib::core
```

---

## 7. Local Search, Pool Management & IO

*Headers: [`include/rkolib/core/method.hpp`](https://github.com/zefilho/rko-solver/blob/main/include/rkolib/core/method.hpp), [`include/rkolib/utils/io.hpp`](https://github.com/zefilho/rko-solver/blob/main/include/rkolib/utils/io.hpp)*

### Core Search & Pool Functions (`rkolib::core`)
- **`CreatePoolSolutions(solver, sizePool)`**: Two-pass pool initialization ensuring consolidated Ideal/Nadir reference points, $\lceil 0.2n \rceil$ clone mutation, and atomic pool refresh.
- **`UpdatePoolSolutions(sol, std::string_view mh, debug, updateMethod)`**: Lock-free atomic pre-filter (mono-objective / Policy `0`) + thread-safe (`pool_lock`) elite pool update supporting Bottom-Half Rank + Min-Max Cosine Similarity (`0`), NSGA-II (`1`), and Spatial Frontier Niche Geometry (`2`).
- **`ReflectKey(double v)`**: Inline `noexcept` reflection of out-of-bounds keys into $[0, 1)$ (with period-2 modular reduction for $|v| > 10^6$).
- **`ShakeSolution(s, betaMin, betaMax, n)`**: 5-move random-key perturbation (*Random*, *Mirror*, *Swap*, *Swap neighbor*, *Block reversal*).
- **`RVND(s, solver, strategy, RKorder)`**: 4-neighborhood Randomized Variable Neighborhood Descent (`SwapLS` $O(20n)$, `InvertLS`, `FareyLS`, `ChaosLS`) capped at 20 explorations.
- **`NelderMeadSearch(x1, solver)`**: Simplex search over random keys (`Blending` with $\mu = 0.01$, `it <= n && ev < n && !SOLVER_SHOULD_STOP`, single-exit safe restoration of `x1`).
- **`readParameters` / `readParametersYaml(std::string_view method, ...)`**: Thread-safe parameter loading using `std::filesystem::path` and fallback resolution (`LoadYamlWithFallback`).
- **`[[nodiscard]]` Utilities**: `sortByFitness`, `randomico`, `irandomico`, `get_time_in_seconds` (`steady_clock`), `ReflectKey`, `Blending`.

### IO Utilities (`rkolib::utils`)
All IO utilities accept non-owning views (`std::span<const T>`, `std::string_view`) and `std::filesystem::path` output directories:

```cpp
struct RunResultSummary {
  std::span<const std::string> algorithms;
  double best_ofv = 0.0;
  std::span<const double> real_objs{};
  double avg_ofv = 0.0;
  std::span<const double> all_ofvs{};
  double best_time = 0.0;
  double total_time = 0.0;
  std::string_view instance;
  std::filesystem::path out_dir = "results";
};

void WriteResults(const RunResultSummary &summary);
void WriteMultiObjectiveResults(const RunResultSummary &summary);
void WriteSolution(std::span<const std::string> algorithms, const core::TSol &s,
                   double time_best, double time_total,
                   std::string_view instance, int dimension,
                   const std::filesystem::path &out_dir = "results");
void WriteSolutionScreen(std::span<const std::string> algorithms,
                         const core::TSol &s, double time_best,
                         double time_total, std::string_view instance,
                         int dimension);
void PrintPoolSolutions(std::span<const core::TSol> pool, int dimension);
void WritePoolSolutions(std::span<const std::string> algorithms,
                        std::span<const core::TSol> pool,
                        std::string_view instance, int dimension,
                        const std::filesystem::path &out_dir = "results");
void WriteConvergenceLog(std::span<const core::ConvergencePoint> history,
                         const std::filesystem::path &out_dir = "results");
```

---

## 8. Registered Metaheuristics (17 Total)

All metaheuristics conform to `std::function<void(const core::TRunData &, RkoSolver &)>` and support multi-copy parallel invocation in `config.yaml` (`- EILS`, `- EILS 3`, or `- EILS: 3`; see [Metaheuristics Catalog](metaheuristics.md) for mathematical details):

| Metaheuristic | Description | Source |
| :--- | :--- | :--- |
| **`SA`** | Simulated Annealing (relative temp $\bar{\Delta}$, $T \le 0.01$, $0.5\,T_0$ reannealing, post-level `RVND(sBest)`, pool diversification, 5-param cycle Q-Learning) | [`src/mh/sa.cpp`](https://github.com/zefilho/rko-solver/blob/main/src/mh/sa.cpp) |
| **`ILS`** | Iterated Local Search (`sCurrent`/`sBest`, `IlsAcceptPolicy::kRestart`, `RVND`, `NelderMeadSearch(sCurrent)`, binary Q-Learning) | [`src/mh/ils.cpp`](https://github.com/zefilho/rko-solver/blob/main/src/mh/ils.cpp) |
| **`EILS`** | Enhanced Iterated Local Search (5 perturbation levels, `Nmax` failures, `RVND`, `NelderMeadSearch`, cycle-based Q-Learning) | [`src/mh/eils.cpp`](https://github.com/zefilho/rko-solver/blob/main/src/mh/eils.cpp) |
| **`AILS-II`** *(alias `AILS2`)* | Adaptive Iterated Local Search II (`Block`/`Scatter`/`Swaps`, $O(n \log n)$ broken-adjacency distance toward $d_\beta$, adaptive $\bar{f}$ acceptance, $\gamma$ windows, 5-window pool restart, 18-state Q-Learning) | [`src/mh/ails2.cpp`](https://github.com/zefilho/rko-solver/blob/main/src/mh/ails2.cpp) |
| **`VNS`** | Variable Neighborhood Search (best-of-10 init, $k=1$ reset + plateau walk, $\beta \le 1$, `RVND`, inner `NelderMeadSearch(s)`, binary Q-Learning) | [`src/mh/vns.cpp`](https://github.com/zefilho/rko-solver/blob/main/src/mh/vns.cpp) |
| **`GRASP`** | Continuous GRASP (exact $q = \lceil \log_2(1/h) \rceil + 1$ `LineSearch`, relative Metropolis $\bar{\Delta}$, offline $\alpha \sim \mathcal{U}(0.1, 0.9)$, `RVND`, `NelderMeadSearch`, 12-state Q-Learning) | [`src/mh/grasp.cpp`](https://github.com/zefilho/rko-solver/blob/main/src/mh/grasp.cpp) |
| **`ALNS`** | Adaptive Large Neighborhood Search (4 Destroy / 3 Repair with Farey-6, roulette weights `33/9/13/0` every 50 steps, selective `RVND`, relative SA, pool diversification, cycle Q-Learning) | [`src/mh/alns.cpp`](https://github.com/zefilho/rko-solver/blob/main/src/mh/alns.cpp) |
| **`TS`** | Tabu Search ($\lceil \nu n \rceil$ sample, 5 adaptive moves `33/9/1` every 20 iters, per-key `tabu[i]`, aspiration by default, copy `RVND`, `NelderMeadSearch`, binary Q-Learning) | [`src/mh/ts.cpp`](https://github.com/zefilho/rko-solver/blob/main/src/mh/ts.cpp) |
| **`BRKGA`** | Biased Random-Key Genetic Algorithm (`const Pop` `PUX` with $b \ne a$, `std::lround`, best-offspring `RVND`, `NelderMeadSearch`, binary Q-Learning) | [`src/mh/brkga.cpp`](https://github.com/zefilho/rko-solver/blob/main/src/mh/brkga.cpp) |
| **`BRKGA-CS`** | BRKGA with Community Search (Pearson LP with `SOLVER_RNG` & 100-pass cap, best-per-community `PromisingLP`, top-5 `RVND`, post-CS binary Q-Learning) | [`src/mh/brkga_cs.cpp`](https://github.com/zefilho/rko-solver/blob/main/src/mh/brkga_cs.cpp) |
| **`PSO`** | Particle Swarm Optimization ($\mathcal{U}(-0.1, 0.1)$ init, ring topology $G^i$, `ReflectKey` + velocity flip, best-particle `RVND`, 20% stagnation restart, binary Q-Learning) | [`src/mh/pso.cpp`](https://github.com/zefilho/rko-solver/blob/main/src/mh/pso.cpp) |
| **`GA`** | Genetic Algorithm (tournament, independent mutation, best-offspring `RVND`, elitism, worst-slot `NelderMeadSearch`, binary Q-Learning) | [`src/mh/ga.cpp`](https://github.com/zefilho/rko-solver/blob/main/src/mh/ga.cpp) |
| **`DE`** | Differential Evolution (per-individual `rand/1` & `current-to-best/1`, `ReflectKey`, $T = \sigma_f(P)(1 - t/T_c)$, best-trial `RVND`, worst-slot NM, binary Q-Learning) | [`src/mh/de.cpp`](https://github.com/zefilho/rko-solver/blob/main/src/mh/de.cpp) |
| **`ACO`** | Continuous Ant Colony Optimization $\text{ACO}_{\mathbb{R}}$ (precomputed Gaussian probs, $\sigma \ge 10^{-3}$, best-ant `RVND`, $\varepsilon_{\min}=0.1$, `NelderMeadSearch`, binary Q-Learning) | [`src/mh/aco.cpp`](https://github.com/zefilho/rko-solver/blob/main/src/mh/aco.cpp) |
| **`EDA`** | Estimation of Distribution Algorithm (`EHBSA/WT` sparse $O(n)$ top-32 edge histogram, prune `< 0.02`, periodic 4-elite pool read, $O(1)$/step `SampleWithTemplate`, best-sampled `RVND`, `Pop[0]` NM, 24-state Q-Learning) | [`src/mh/eda.cpp`](https://github.com/zefilho/rko-solver/blob/main/src/mh/eda.cpp) |
| **`IPR`** | Implicit Path-Relinking ($\lceil \alpha_b n \rceil$ blocks, `enum class PRType` 6 strategies, strict/Pareto pool filter, YAML-configured 18-state Q-Learning) | [`src/mh/ipr.cpp`](https://github.com/zefilho/rko-solver/blob/main/src/mh/ipr.cpp) |
| **`MultiStart`** | Parameter-free continuous random-key sampling baseline | [`src/mh/multistart.cpp`](https://github.com/zefilho/rko-solver/blob/main/src/mh/multistart.cpp) |
