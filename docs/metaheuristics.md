# Metaheuristics Catalog

`RKOSolver` registers **17 metaheuristics** in `RkoSolver::initializeRegistry()` (`src/mh/`), all operating purely on continuous random-key vectors $\mathbf{x} \in [0, 1)^n$ and conforming to the uniform signature:

```cpp
void MH(const rkolib::core::TRunData &runData, rkolib::RkoSolver &solver);
```

Each active metaheuristic listed in `config/yaml/config.yaml` (including multiple independent copies via `- EILS 3` or `- EDA: 2`) executes asynchronously in its own dedicated OpenMP thread, cooperating through the thread-safe `SOLVER_POOL` and respecting the shortened cycle budget `GetEffectiveCycleTime(runData)` and `SOLVER_SHOULD_STOP` global deadline. All internal helper routines follow C++20 HPC standards: Parameter Objects (`SaParams`/`SaState`, `AlnsParams`/`AlnsState`, `EdaParams`/`SparseEdgeHistogram`, `Ails2Params`/`Ails2OperatorTracker`, `TsParams`, `IprConfig`, `GraspStepState`, `PsoSwarm`/`PsoParams`, etc.) keep every function signature concise, and STL `<ranges>` algorithms are used throughout.

---

## 1. Trajectory & Neighborhood Metaheuristics

### 1.1 Simulated Annealing (`SA` — `src/mh/sa.cpp`)
- **Controlled Parameters (5)**: $SA_{\max}, \alpha_{\text{SA}}, \beta_{\min}, \beta_{\max}, T_0$.
- **Relative-Temperature Metropolis**: Maintains a scale-free moving average $\bar{\Delta} \leftarrow 0.99 \bar{\Delta} + 0.01 |\Delta|$ of cost changes, accepting $\Delta \le 0$ directly and $\Delta > 0$ with probability $\exp(-\Delta / \max(10^{-12}, T \cdot \bar{\Delta}))$.
- **Post-Level `RVND`, Reannealing & Diversification**: Whenever `sBest` improves at a temperature level, applies `RVND(sBest)` and resumes from `s = sBest`, complemented by time-gated `NelderMeadSearch(s, solver)`. Cools geometrically ($T \leftarrow \alpha_{\text{SA}} T$) until $T \le 0.01$, reannealing subsequent cycles at $T \leftarrow 0.5 \, T_0$. If a cooling cycle finishes without improving `sBest`, diversifies `s` from a random elite solution in `SOLVER_POOL` (fallback: 30% `ShakeSolution` on `sBest`).
- **Cycle-Based Q-Learning**: Takes 1 decision per complete cooling cycle over all **5 parameters** (including $T_0$) with binary reward $R \in \{0, 1\}$.

### 1.2 Iterated Local Search (`ILS` — `src/mh/ils.cpp`)
- **Controlled Parameters (2)**: $\beta_{\min}, \beta_{\max}$.
- **Mechanics**: Generates an initial random-key vector refined immediately by `RVND` to initialize both the accepted local optimum `sCurrent` and the global incumbent `sBest`. Each iteration perturbs `sCurrent` via `ShakeSolution(betaMin, betaMax)` and applies `RVND` to obtain `sBestLine`.
- **Restart Acceptance & Intensification**: Uses `IlsAcceptPolicy::kRestart` (`enum class IlsAcceptPolicy`), updating `sCurrent = sBestLine` whenever $f(\mathbf{s}_{\text{BestLine}}) < f(\mathbf{s}_{\text{Current}})$ or after `ILS_MAX_NO_IMPROV = 10` stagnant iterations (`Iter - IterImprov >= 10`). Time-gated `NelderMeadSearch` acts directly on `sCurrent` (resetting `IterImprov` if improved).
- **Online Reward**: Binary reward $R \in \{0, 1\}$ per iteration.

### 1.3 Enhanced Iterated Local Search (`EILS` — `src/mh/eils.cpp`)
- **Controlled Parameters (3)**: $\beta_{\min}, \beta_{\max}, N_{\max}$.
- **Mechanics**: Maintains an elite local optimum $\mathbf{s}^*$ (`sBest`, initialized via `RVND`) and escalates perturbation across $L = 5$ deterministic linear levels (`EILS_NUM_LEVELS = 5`):

$$\beta_\ell = \beta_{\min} + \ell \cdot \frac{\beta_{\max} - \beta_{\min}}{L - 1}, \qquad \ell \in \{0, 1, 2, 3, 4\}$$

- **Level Escalation Schedule**: Every iteration perturbs $\mathbf{s}^*$ with fixed intensity $\beta_\ell$ (`ShakeSolution(sLine, beta, beta, n)`), applies `RVND`, and checks time-gated `NelderMeadSearch(sBest, solver)`. Any strict improvement over $\mathbf{s}^*$ sets `cycleImprov = 1` and immediately restarts a fresh cycle at $\ell = 0$; otherwise `numFail` increments, advancing $\ell \leftarrow \ell + 1$ after $N_{\max}$ consecutive failures and completing the cycle once $\ell = 5$.
- **Cycle-Synchronized Q-Learning**: Selects $(\beta_{\min}, \beta_{\max}, N_{\max})$ at the start of each level cycle (`Maintain` on the first cycle) and updates $Q(s_t, a_t)$ at cycle completion with binary reward $R = \text{cycleImprov} \in \{0, 1\}$.

### 1.4 Adaptive Iterated Local Search II (`AILS-II` — `src/mh/ails2.cpp`)
- **Controlled Parameters (3)**: $d_\beta$ (target broken-adjacency distance), $\eta$ (acceptance threshold factor), $\gamma$ (window / adaptation length). *(Registered as `"AILS-II"`, with alias `"AILS2"`.)*
- **3 Adaptive Perturbation Operators**: Each iteration picks uniformly among `Block` (circular segment of $k = \min(n, \max(2, \text{round}(\omega_h n)))$ sorted keys: 50% random reset / 25% reverse / 25% shuffle), `Scatter` ($k$ distinct random resets), and `Swaps` ($k$ random swaps), initialized with $\boldsymbol{\omega} = (0.10, 0.08, 0.10)$ and intensified via `RVND`.
- **Broken-Adjacency Distance Control ($O(n \log n)$)**: Measures $d(\chi^{\text{ref}}, \chi'') = \frac{1}{n-1}|\{i : |\text{pos}[\pi_i] - \text{pos}[\pi_{i+1}]| \ne 1\}|$ and every $\gamma$ uses of operator $h$ adjusts $\omega_h \leftarrow \text{clamp}(\omega_h \cdot \text{clamp}(0.5 + 0.5\, d_\beta / \max(\bar{d}_h, 0.01), 0.67, 1.5), 0.01, 0.50)$.
- **Adaptive Acceptance, Windows & Pool Restart**: Accepts $\chi^{\text{ref}} \leftarrow \chi''$ when $f(\chi'') \le f(\chi^{\text{best}}) + \eta \max(0, \bar{f} - f(\chi^{\text{best}}))$ (updating $\bar{f} \leftarrow 0.5\bar{f} + 0.5\bar{f}_{\text{win}}$ after each $\gamma$-iteration window), applies time-gated `NelderMeadSearch` to $\chi^{\text{ref}}$, restarts $\chi^{\text{ref}}$ from `SOLVER_POOL` after **5** non-improving windows, and takes 1 Q-Learning decision per window (18 states, binary reward $R \in \{0, 1\}$).

### 1.5 Variable Neighborhood Search (`VNS` — `src/mh/vns.cpp`)
- **Controlled Parameters (2)**: $k_{\max}, \beta_{\min}$.
- **Initialization**: Samples **10** random initial solutions, initializes `sBest` and `s` with the best candidate, and submits `sBest` to `SOLVER_POOL`.
- **Mechanics**: Iterates over neighborhoods $k \in \{1, \dots, k_{\max}\}$, sampling $\beta \sim \mathcal{U}(\min(1, k\beta_{\min}), \min(1, (k+1)\beta_{\min}))$, perturbing `s` via `ShakeSolution(beta, beta)`, and applying `RVND`. Any strict improvement over `s` accepts `s = sBestLine` and resets $k \leftarrow 1$; equal-cost solutions walk along plateaus (`s = sBestLine`) while incrementing $k \leftarrow k + 1$.
- **Inner Intensification & Reward**: Evaluates time-gated `NelderMeadSearch(s, solver)` inside the inner loop (resetting $k \leftarrow 1$ whenever `s` improves) and updates Q-Learning at cycle end with binary reward $R \in \{0, 1\}$.

### 1.6 Continuous Greedy Randomized Adaptive Search Procedure (`GRASP` — `src/mh/grasp.cpp`)
- **Controlled Parameters (3)**: $\alpha_{\text{GRASP}}, h_s, h_e$.
- **Bidirectional Grid `LineSearch`**: For coordinate $i$ and step $h$, builds the candidate grid $\{s_i\} \cup \{s_i \pm \tau h \in [0, 1)\}$, shuffles it via `SOLVER_RNG`, and evaluates $q = \min(|\text{grid}|, \lceil \log_2(1/h) \rceil + 1)$ candidates.
- **Randomized Adaptive Reconstruction**: Partially randomizes $\lceil n \cdot \mathcal{U}(0.3, 0.7) \rceil$ keys (`UnFixed`), evaluates $k_{\max} = \max(2, \lfloor 0.1 |\text{UnFixed}| \rfloor)$ unfixed coordinates via `LineSearch`, computes the RCL threshold via `std::lerp(minG, maxG, alpha)`, and fixes one randomly chosen RCL coordinate.
- **Scale Halving & Relative Metropolis**: Applies `RVND` to the constructed solution; halves $h \leftarrow h / 2$ whenever `sBest` does not improve, updates working solution `s` via greedy + relative-temperature Metropolis ($\bar{\Delta} \leftarrow 0.9 \bar{\Delta} + 0.1 \Delta$, $T = 1 - t / T_c$), and checks time-gated `NelderMeadSearch(s, solver)` at every scale step $h \ge h_e$ (submitting to `SOLVER_POOL` only on actual improvements).
- **Control Modes**: Offline mode draws $\alpha_{\text{GRASP}} \sim \mathcal{U}(0.1, 0.9)$ at each construction; online Q-Learning tunes 12 states with binary reward $R \in \{0, 1\}$.

### 1.7 Adaptive Large Neighborhood Search (`ALNS` — `src/mh/alns.cpp`)
- **Controlled Parameters (4)**: $\beta_{\min}, \beta_{\max}, T_0, \alpha$. *(Replaces legacy `LNS` in `RKO v3`.)*
- **4 Destroy & 3 Repair Operators**: Destroys $K \in [\lceil \beta_{\min} n \rceil, \lceil \beta_{\max} n \rceil]$ keys via `Random`, `Related` (keys closest in value to a seed key), `Segment` (cyclic consecutive slice), or `Pool` (keys differing from a random elite solution). Repairs via `Greedy` (6 random intervals of $\mathcal{F}_7$ per key, preserving full `TSol::objs`), `Random`, or `Pool`.
- **Adaptive Roulette Weights**: Updates operator weights every **50 steps** ($\eta = 0.1$, floor `0.05`) using scores **`33`** (new `sBest`), **`9`** (improved `s`), **`13`** (worse solution accepted by Metropolis), and **`0`** (rejected).
- **Selective `RVND`, Relative SA & Diversification**: Applies `RVND` only when $f(\chi') < f(\chi)$ or $(\bar{\Delta} > 0 \land f(\chi') - f(\chi^{\text{best}}) \le \bar{\Delta})$; accepts via relative-temperature Metropolis ($T_0$ on first cycle, `0.3 * T0` reannealing, $T \le 0.01$); diversifies from `SOLVER_POOL` if a cycle fails to improve `sBest`; updates Q-Learning once per cooling cycle with binary reward $R \in \{0, 1\}$.

### 1.8 Tabu Search (`TS` — `src/mh/ts.cpp`)
- **Controlled Parameters (5)**: $\text{maxNoImprovement}, \text{tabuTenure}, \nu \, (\text{neighborhoodSize}), \beta_{\min}, \beta_{\max}$.
- **Linear Neighborhood & 5 Adaptive Moves**: Samples $\lceil \nu n \rceil$ neighbors per iteration using a pre-sorted key order $\pi$ and roulette-wheel selection over 5 moves: `Swap`, `Insert` (midpoint in $\pi$), `Block` (reversal up to $0.2n$ in $\pi$), `Reassign` (50% uniform / 50% `ReflectKey` step in $[-0.1, 0.1]$), and `Mirror`. Weights adapt every **20 iterations** ($\eta = 0.1$, floor `0.05`, scores **`33 / 9 / 1`**).
- **Per-Key Tabu Memory, Aspiration & Copy `RVND`**: Tracks `tabu[i]` per modified key capped at $\min(\text{tenure}, \lfloor 0.25 n \rfloor)$ with global aspiration and *aspiration by default* (applies best tabu neighbor if all are tabu). Applies `RVND` on a **copy** whenever `s` beats `sBest` (preserving the tabu trajectory `s`), clears `tabu` on `ShakeSolution` diversification, checks time-gated `NelderMeadSearch`, and uses binary Q-Learning reward $R \in \{0, 1\}$.

---

## 2. Population, Evolutionary & Swarm Metaheuristics

### 2.1 Biased Random-Key Genetic Algorithm (`BRKGA` — `src/mh/brkga.cpp`)
- **Controlled Parameters (4)**: $p, p_e, p_m, \rho_e$ (with `std::lround` partition sizes and dynamic `UpdatePopSize`).
- **Safe `PUX` & Offspring `RVND`**: Samples distinct parents ($b \ne a$) from `const Pop` without mutating the population in-place, applies `RVND` to the **best offspring** generated each generation before sorting `Pop`, applies time-gated `NelderMeadSearch` to `Pop[0]`, and uses binary Q-Learning reward $R \in \{0, 1\}$.

### 2.2 BRKGA with Community Search (`BRKGA-CS` — `src/mh/brkga_cs.cpp`)
- **Controlled Parameters (4)**: $p, p_e, p_m, \rho_e$.
- **Deterministic Community Detection & Top-5 `RVND`**: Builds a Pearson correlation graph ($\sigma > 0.6$) across the sorted elite set (`std::lround(p * pe)`) and runs Label Propagation (`LP`) using `SOLVER_RNG` capped at **100 passes**. Selects the **best (first)** elite member of each community deterministically (`PromisingLP`), applies `ChaoticInd` to non-representatives and `RVND` to up to **5 representatives** (`i < 5`), and runs `UpdateQValue` with binary reward $R \in \{0, 1\}$ **after** community local search.

### 2.3 Genetic Algorithm (`GA` — `src/mh/ga.cpp`)
- **Controlled Parameters (3)**: $\text{sizePop}, p_{\text{cros}}, p_{\text{mut}}$.
- **Mechanics**: Tournament selection, uniform crossover ($p_{\text{cros}}$) with **independent** gene-wise mutation ($p_{\text{mut}}$) decoding only modified offspring, `RVND` on the best offspring of the generation, **elitism** (preserving the best parent if better than the worst offspring), worst-individual replacement on `NelderMeadSearch` improvement, fitness-sorted pruning in `UpdatePopulation`, and binary Q-Learning reward $R \in \{0, 1\}$.

### 2.4 Particle Swarm Optimization (`PSO` — `src/mh/pso.cpp`)
- **Controlled Parameters (4)**: $P_{\text{size}}, c_1, c_2, w$.
- **Ring Topology, Reflection & Anti-Stagnation Restart**: Initializes velocities in $\mathcal{U}(-0.1, 0.1)$, guides each particle by its circular ring neighborhood $G^i = \arg\min\{P^{i-1}, P^i, P^{i+1}\}$, reflects out-of-bounds keys via `ReflectKey` while inverting velocity ($v_j \leftarrow -v_j$), applies `RVND` to the best particle per generation, injects `NelderMeadSearch` improvements into the **worst** `Pbest`, restarts **20%** of particles after **20** stagnant generations (50% Pool / 50% random, preserving `Pbest`), and uses binary Q-Learning reward $R \in \{0, 1\}$.

### 2.5 Differential Evolution (`DE` — `src/mh/de.cpp`)
- **Controlled Parameters (3)**: $\text{sizePop}, Cr, F$ (with sorted pruning in `UpdatePopulationDE`).
- **Per-Individual Strategy & Relative-StdDev Acceptance**: Chooses `DE/rand/1` or `DE/current-to-best/1` (50/50) **once per individual**, repairs keys via `ReflectKey`, accepts worsening trials under population-scaled temperature $T = \sigma_f(P)(1 - t / T_c)$, applies `RVND` **once per generation** to the best trial vector, injects `NelderMeadSearch` improvements into the **worst** member of `PopNew`, and uses binary Q-Learning reward $R \in \{0, 1\}$.

### 2.6 Continuous Ant Colony Optimization (`ACO` / $\text{ACO}_{\mathbb{R}}$ — `src/mh/aco.cpp`)
- **Controlled Parameters (4)**: $k = \text{archive\_size}, m = \text{num\_ants}, q, \xi$ ($\varepsilon_{\min} = 0.1$, binary reward $R \in \{0, 1\}$).
- **Gaussian Solution Archive & Best-Ant `RVND`**: Precomputes rank-based Gaussian selection probabilities once per generation, enforces standard deviation floor $\sigma_{l,d} \ge 10^{-3}$, applies `RVND` to the **best ant** of the generation before merging into archive $T$, and runs time-gated `NelderMeadSearch` on $T[0]$.

### 2.7 Estimation of Distribution Algorithm (`EDA` — `src/mh/eda.cpp`)
- **Controlled Parameters (4)**: $p$ (population size), $\text{cut}$ (resampled fraction), $\alpha$ (histogram learning rate), $\varepsilon$ (smoothing exploration).
- **Sparse $O(n)$ Edge Histogram (`EHBSA/WT`)**: Learns weighted successor lists `adj[u]` (capped at **32** heaviest edges, pruned below `0.02`) over circular consecutive pairs $(\pi_k, \pi_{(k+1) \bmod n})$ of the top **40%** of the population (forward $+1/|\mathcal{T}|$, reverse $+0.5/|\mathcal{T}|$, EMA bootstrap on generation 1 and rate $\alpha$ thereafter). Every **3rd generation** (`gen % 3 == 1`), injects up to **4** distinct elites from `SOLVER_POOL` into the training set.
- **Zero-Allocation $O(1)$/Step `SampleWithTemplate`**: Keeps a circular segment of $L = n - \max(2, \text{round}(\text{cut}\cdot n))$ positions from an elite template (or a read pool elite with probability `0.25`), rebuilds the remaining positions via `adj[u]` roulette / $\varepsilon$-smoothing using swap-and-pop $O(1)$ unplaced tracking, and reassigns the template's exact sorted key values.
- **Intensification & Q-Learning**: Applies `RVND` to the best sampled individual, runs time-gated `NelderMeadSearch` on `Pop[0]`, dynamically resizes `Pop` when $p$ changes online, and updates Q-Learning once per generation (24 states, binary reward $R \in \{0, 1\}$).

---

## 3. Pool Trajectory Hybridization & Baseline

### 3.1 Implicit Path-Relinking (`IPR` — `src/mh/ipr.cpp`)
- **Controlled Parameters (2, YAML-configurable)**: $\alpha_{\text{block}}$ and `enum class PRType` (`kOneWay`, `kBackForth`, `kMixed`, `kGrapr`, `kTruncated`, `kExternal`; 18 online states; offline uses $\alpha = 0.10$, `PRType::kOneWay`). Partitions keys into blocks of size $\lceil \alpha_{\text{block}} n \rceil$, submits improvements to `SOLVER_POOL` only when $f(\chi^p) < \min\{f(\chi^a), f(\chi^g)\}$ (with Pareto non-dominance safeguard for multi-objective policies `1` and `2`).

### 3.2 MultiStart (`MultiStart` — `src/mh/multistart.cpp`)
- Parameter-free pure random-key sampler in $[0, 1)^n$, serving as an optimization baseline and continuous source of global diversity for `SOLVER_POOL`.

---

## 4. Consolidated Hyperparameter Grid (`param-offline.yaml` & `param-online.yaml` — Doc v3b Table 3)

| Metaheuristic | Parameters | Offline (`control_mode: 0`) | Online Grid (`control_mode: 1`) | $|\mathcal{S}|$ |
| :--- | :--- | :--- | :--- | :---: |
| **`BRKGA`** | $p, p_e, p_m, \rho_e$ | `987, 0.20, 0.15, 0.65` | `{300, 400, 500} × {0.10, 0.15, 0.20}² × {0.60, 0.65, 0.70}` | `81` |
| **`BRKGA-CS`** | $p, p_e, p_m, \rho_e$ | `610, 0.20, 0.001, 0.65` | `{377, 610, 987} × {0.15, 0.20, 0.25} × {0.01, 0.02, 0.03} × {0.60, 0.65, 0.70}` | `81` |
| **`SA`** | $SA_{\max}, \alpha, \beta_{\min}, \beta_{\max}, T_0$ | `100, 0.97, 0.01, 0.05, 1.0` | `{100, 200, 300} × {0.95, 0.97, 0.99} × {0.01, 0.02, 0.03} × {0.04, 0.05, 0.06} × {0.25, 0.5, 1.0}` | `243` |
| **`GRASP`** | $\alpha_G, h_s, h_e$ | `0.10*, 0.125, 0.00098` | `{0.10, 0.15, 0.20} × {0.0625, 0.125} × {0.00049, 0.00098}` | `12` |
| **`ILS`** | $\beta_{\min}, \beta_{\max}$ | `0.10, 0.20` | `{0.05, 0.10, 0.15} × {0.15, 0.20, 0.25}` | `9` |
| **`EILS`** | $\beta_{\min}, \beta_{\max}, N_{\max}$ | `0.10, 0.20, 3` | `{0.05, 0.07, 0.10} × {0.15, 0.20, 0.25} × {3, 5, 10}` | `27` |
| **`VNS`** | $k_{\max}, \beta_{\min}$ | `5, 0.05` | `{5, 8, 10} × {0.02, 0.04, 0.05}` | `9` |
| **`PSO`** | $P_{\text{size}}, c_1, c_2, w$ | `200, 2.05, 2.05, 0.73` | `{100, 200, 300} × {1.95, 2.00, 2.05}² × {0.73, 0.74, 0.75}` | `81` |
| **`GA`** | $\text{sizePop}, p_c, p_m$ | `400, 0.98, 0.005` | `{200, 400, 600} × {0.90, 0.95, 0.98} × {0.02, 0.03, 0.05}` | `27` |
| **`ALNS`** | $\beta_{\min}, \beta_{\max}, T_0, \alpha$ | `0.10, 0.30, 0.5, 0.95` | `{0.05, 0.10, 0.15} × {0.15, 0.20, 0.25} × {0.25, 0.5, 1.0} × {0.95, 0.96}` | `54` |
| **`DE`** | $\text{sizePop}, Cr, F$ | `200, 0.50, 0.50` | `{100, 200, 300} × {0.40, 0.50, 0.60} × {0.50, 0.55, 0.60}` | `27` |
| **`TS`** | $\text{maxNoImp}, \text{ten}, \nu, \beta_{\min}, \beta_{\max}$ | `1000, 20, 0.50, 0.05, 0.25` | `{500, 1000} × {10, 20} × {0.70, 0.80, 0.90} × {0.05} × {0.25}` | `12` |
| **`ACO`** | $k, m, q, \xi$ | `50, 2, 0.01, 0.85` | `{50, 75} × {2, 3} × {0.01, 0.1, 0.3} × {0.80, 0.85}` | `24` |
| **`EDA`** | $p, \text{cut}, \alpha, \varepsilon$ | `40, 0.35, 0.20, 0.10` | `{30, 50} × {0.20, 0.35, 0.50} × {0.15, 0.30} × {0.05, 0.20}` | `24` |
| **`AILS-II`** | $d_\beta, \eta, \gamma$ | `0.15, 0.15, 15` | `{0.08, 0.15, 0.25} × {0.05, 0.15, 0.30} × {10, 20}` | `18` |
| **`IPR`** | $\alpha_{\text{block}}, \text{typePR}$ | `0.10, 0 (kOneWay)` | `{0.05, 0.10, 0.20} × {0, 1, 2, 3, 4, 5}` | `18` |
| **`MultiStart`** | — | Parameter-free | Parameter-free | — |

*\*In offline mode, `GRASP` draws $\alpha_G \sim \mathcal{U}(0.1, 0.9)$ at each construction (Doc v3 Table 3, footnote a).*

