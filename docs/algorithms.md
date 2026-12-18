# Algorithms & Control Mechanisms

This page documents the transversal mathematical and algorithmic mechanisms shared across **RKOSolver**: **Online Q-Learning**, **Local Search (`RVND` & Time-Gated `NelderMeadSearch`)**, **Implicit Path-Relinking (`IPR`)**, **Multi-Objective Scalarization**, and **Elite Pool Diversity Management**.

For individual algorithm mechanics and parameter grids of all 17 registered metaheuristics, see the [Metaheuristics Catalog](metaheuristics.md).

---

## 1. Online Q-Learning Parameter Control

When `control_mode: 1` is enabled in `config/yaml/config.yaml`, each metaheuristic adapts its hyperparameters online by navigating a discrete Markov Decision Process (MDP) over parameter configurations.

### 1.1 M/D/A Adjacent Action Topology

Each parameter $j \in \{0, \dots, m - 1\}$ has an ordered list of candidate values $P_j = \{v_{j,0} < \dots < v_{j,n_j - 1}\}$, forming the Cartesian state space $\mathcal{S} = P_0 \times \dots \times P_{m-1}$ of size $|\mathcal{S}| = \prod_{j=0}^{m-1} n_j$. Rather than connecting every state to all Hamming-distance-1 neighbors in $O(|\mathcal{S}|^2)$, `CreateStates` builds an adjacent transition graph via `stride` in $O(|\mathcal{S}| \cdot m)$:

$$\text{stride}[j] = \frac{|\mathcal{S}|}{\prod_{r=0}^{j} n_r}, \qquad c_j(i) = \left\lfloor \frac{i}{\text{stride}[j]} \right\rfloor \bmod n_j$$

- **Maintain (`M`)**: Stay in the current state $i \to i$.
- **Decrease (`D`)**: Step one parameter $j$ down to $v_{j, c_j(i) - 1}$ (`i - stride[j]`) when $c_j(i) > 0$.
- **Increase (`A`)**: Step one parameter $j$ up to $v_{j, c_j(i) + 1}$ (`i + stride[j]`) when $c_j(i) < n_j - 1$.

Every state therefore has between $1 + m$ (grid corners) and $1 + 2m$ (interior states) feasible actions (initialized with optimistic priors $Q_0(s, a) \sim \mathcal{U}(0.005, 0.01)$), ensuring smooth, physically meaningful parameter transitions.

### 1.2 Capped Relative Improvement (`ComputeDelta`) and Exploration Floor

To prevent a single large jump (e.g., leaving a penalized infeasible region or crossing zero) from collapsing exploration $\varepsilon \to 0$, relative improvement is computed by `ComputeDelta`:

$$\delta = \min\!\left(\frac{f^*_{\text{old}} - f^*_{\text{new}}}{|f^*_{\text{old}}|}, \; \delta_{\max}\right), \quad \delta_{\max} = 0.1$$

- Returns `0.0` if $f^*_{\text{new}} \ge f^*_{\text{old}}$.
- Returns $\delta_{\max} = 0.1$ if $f^*_{\text{new}} < f^*_{\text{old}}$ and $|f^*_{\text{old}}| < 10^{-12}$.

Before choosing the next action, `SetQLParameter` updates $\varepsilon$, learning rate $\alpha_t$ (`lf`), and discount factor $\gamma$ (`df`):

$$\varepsilon \leftarrow \max\!\big(\varepsilon_{\min}, \; \varepsilon \cdot (1 - \text{clamp}(\delta, 0, 1))\big)$$

$$\text{lf} = \max\!\left(0.01, \; 1.0 - 0.9 \cdot \frac{t}{\max(10^{-6}, T_c)}\right), \qquad \text{df} = 0.8$$

where $\varepsilon_{\min} = 0.10$ uniformly across all 16 Q-Learning metaheuristics (including `ACO`, `EDA`, and `AILS-II`), and $T_c = \min\{r \cdot T_{\max}, T_{\max} - \text{elapsed}\}$ is the effective floating-point duration of the current cycle (`GetEffectiveCycleTime`). Every metaheuristic emits a **scale-independent binary reward** $R \in \{0.0, 1.0\}$ (`1.0` if the epoch improved the MH's best solution, `0.0` otherwise). Depending on the paradigm, epochs operate either **per iteration/generation** (`ILS`, `TS`, `BRKGA`, `BRKGA-CS` after community local search, `GA`, `PSO`, `DE`, `ACO`, `EDA`, `IPR`) or **per complete multi-step cycle/window** (`SA` and `ALNS` per cooling cycle, `VNS` over $k = 1 \dots k_{\max}$, `GRASP` over grid scales $h_s \to h_e$, `EILS` over its 5 perturbation levels, and `AILS-II` per window of $\gamma$ iterations).

### 1.3 Bellman Update & Conditional `UpdateMaxQ`

After observing reward $R$, `UpdateQValue` transitions $s_t \to s_{t+1} = \text{Ai}[s_t][a_t]$ and applies the Bellman update:

$$Q(s_t, a_t) \leftarrow Q(s_t, a_t) + \text{lf} \cdot \big(R + \text{df} \cdot \max_{a'} Q(s_{t+1}, a') - Q(s_t, a_t)\big)$$

- If the updated $Q(s_t, a_t) > \text{maxQ}(s_t)$, both `maxQ` and `maxA` are updated in $O(1)$.
- Only when the previously greedy action (`at == S[st].maxA`) decreases in value does `UpdateMaxQ` rescan `S[st].Qa` in $O(|\text{Ai}|)$.

### 1.4 Q-Table Persistence (`SaveQTable` / `LoadQTable`)

- At startup (right after `CreateStates`), each online metaheuristic calls `LoadQTable(S, method)` **only when `qtable_load: 1`** (disabled by default, `0`, to preserve statistical independence across runs).
- When a single copy of a metaheuristic is active (`copy_total == 1`), persistence uses `results/QTable_<method>.txt`. When multiple independent copies run in parallel (`copy_total > 1`, e.g., `- EILS 3`), each copy saves to its own `results/QTable_<method>_<k>.txt` (`k = 1..copy_total`) to prevent silent overwrites, and `LoadQTable` falls back automatically to `results/QTable_<method>.txt` if the per-copy file does not exist yet.
- A saved file is loaded **only if** its topology (`numStates`, `numPar`, parameter values per state within $10^{-9}$, `Qa.size()`, and action targets `Ai`) matches the current state space; otherwise the freshly initialized $\mathcal{U}(0.005, 0.01)$ Q-Table is kept safely.
- On exit, `SaveQTable(S, st, method)` persists the learned Q-Table under `#pragma omp critical(qtable_io_lock)` **only when `qtable_save: 1`** (enabled by default).

---

## 2. Shared Operators, `RVND` & Deterministic Nelder-Mead

### 2.1 Shared Perturbation & Key Operators (`ReflectKey`, `ShakeSolution`, `Blending`)

- **`Xoshiro256pp` (`include/rkolib/core/rng.hpp`)**: Each thread owns a cache-line-aligned `Xoshiro256pp` engine (`sizeof(PaddedRng) == 64`, `SplitMix64`-seeded with `baseSeed + 1 + tid`) with inline 53-bit uniform `[0, 1)` (`nextUnit()`) and 32-bit multiply-shift integer `[a, b]` (`nextInt()`), satisfying `std::uniform_random_bit_generator`.
- **`ReflectKey(double v)`**: Reflects out-of-bounds keys back into $[0, 1)$ (reducing modularly by period $2.0$ for $|v| > 10^6$), used by `ChaosLS`, `DE`, `PSO`, and `TS`.
- **`ShakeSolution(s, betaMin, betaMax, n)`**: Perturbs $K = \min\{n, \lfloor \beta n \rfloor + 1\}$ keys using 5 uniformly sampled moves: *Random*, *Mirror* ($1 - r_i$), *Swap*, *Swap neighbor*, and **Block reversal** (reversing a contiguous segment of length $\ell \ge 2$ in the key-sorted permutation $\pi$, acting as 2-opt for sorting decoders).
- **`Blending(s1, s2, factor, n)`**: Uniform crossover ($\rho = 0.5$) with optional complementation (`factor == -1`) and random-key mutation probability $\mu = 0.01$, implemented with geometric skip ($\lfloor \ln u / \ln(1 - \mu) \rfloor$) and 64-bit bit-packed parent selection ($\approx \mu n + n/64$ RNG draws instead of $2n$).

### 2.2 Decoupled 4-Neighborhood `RVND`

`RVND` (`src/core/method.cpp`) explores **four** problem-independent neighborhoods with a hard cap of `5 * 4 = 20` explorations (`kMaxExplorations = 20`), resetting the active neighborhood list whenever an improvement is found, checking the global cycle deadline via `SOLVER_SHOULD_STOP`, and honoring `local_search_strategy` (`1` = First Improvement, `2` = Best Improvement):

1. **`SwapLS`**: Evaluates $M = \min\{n(n-1)/2, \; 20n\}$ pairs — full enumeration when $n(n-1)/2 \le 20n$, or a random sample of $20n$ distinct pairs for linear $O(n)$ scalability.
2. **`InvertLS` (Mirror LS)**: Complementary inversion $r_k \leftarrow 1.0 - r_k$ ($O(n)$).
3. **`FareyLS`**: Sampling across the 18 subintervals of the order-7 Farey sequence $\mathcal{F}_7$ ($18n$ evaluations).
4. **`ChaosLS`**: Ergodic **Kent map** ($a=0.4$, folding all keys of `s.rk` + 50 burn-in steps) seeding a two-step Heun Lorenz attractor ($\sigma=10, \varrho=28, b=8/3, \Delta t=0.01$, 500-step burn-in, 20 steps/move, calibrated scale $S_L=12.0$) and a continuously guarded logistic map (Kent + golden-ratio $\varphi^{-1}$ reinjection near critical points, arcsine coordinate transform). Uses quadratic inertia $\omega(p)=1-p^2$, decaying radius ceiling $r_{\max}(p)=\max(0.05, \omega(p))$ ($r_0=0.45, r_{\min}=0.05$, contraction $0.85\times$, expansion $1.5\times$ every $n$ failures), hybrid attraction ($\alpha=0.25$) toward `sBest` on a decoupled trajectory `sCur`, and heavy-tailed **Cauchy sparse escape** ($\gamma_C=0.15$ on $\min(2,n)$ keys after `fails > 4n` in `strategy == 1`) over $18n$ moves with `ReflectKey` and full multi-objective `TSol::objs` rollback safety.

`NelderMeadSearch` is decoupled from `RVND` so it never inflates the cost of inner local-search calls.

### 2.3 Time-Gated `NelderMeadSearch` Trigger & Feedback Injection

Across all **15 search metaheuristics** (`SA`, `ILS`, `EILS`, `AILS-II`, `VNS`, `GRASP`, `ALNS`, `TS`, `BRKGA`, `BRKGA-CS`, `GA`, `PSO`, `DE`, `ACO`, `EDA`), `NelderMeadSearch` builds a 3-vertex simplex using two elite solutions sampled under `pool_lock` from `SOLVER_POOL`, initializes $\chi^{bb} = \chi^0$ (centroid via `Blending`), and iterates while `iter_count <= n && eval_count < n && !SOLVER_SHOULD_STOP`, returning $\chi^{bb}$ on single exit only if $f(\chi^{bb}) < f(\chi^{\text{orig}})$:

```cpp
if (const double deltaT_NM = currentTime - lastNM_time;
    (improv && deltaT_NM >= tauMinNM_sec) || (deltaT_NM >= tauMaxNM_sec)) {
    NelderMeadSearch(targetSol, solver);
    currentTime = static_cast<float>(get_time_in_seconds() - start_timeMH);
    lastNM_time = currentTime;
}
```

- **Per-Iteration `improv = 0` Reset**: Every metaheuristic resets `improv = 0` at the top of each epoch/generation so `improv == 1` strictly reflects a fresh improvement even in offline mode.
- **Population & Trajectory Feedback**:
  - Trajectory MHs (`SA`, `ILS`, `EILS`, `AILS-II`, `VNS`, `GRASP`, `ALNS`, `TS`) apply `NelderMeadSearch` directly to the active working/reference trajectory (`s`, `sRef`, or `sBest`).
  - Population/Swarm MHs (`GA`, `PSO`, `BRKGA`, `BRKGA-CS`, `DE`, `ACO`, `EDA`) refine the incumbent and replace `Pop[0]`/`T[0]` or the **worst** member (`PopNew` in `GA`/`DE`, `Pbest` in `PSO`).

---

## 3. Implicit Path-Relinking (`IPR`)

`IPR` (`src/mh/ipr.cpp`) runs concurrently on its own OpenMP thread, pairing distinct elite solutions $(x^s, x^g)$ sampled from `SOLVER_POOL` under `#pragma omp critical(pool_lock)`. If the pool has fewer than 2 solutions at startup, the thread waits cooperatively instead of terminating.

### 3.1 Contiguous Block Partitioning

Given dimension $n$ and block fraction $\alpha \in \{0.05, 0.10, 0.20\}$:

$$b = \text{clamp}(\lceil \alpha n \rceil, 1, n), \qquad m = \left\lceil \frac{n}{b} \right\rceil = \frac{n + b - 1}{b}$$

Each block $\ell \in \{0, \dots, m - 1\}$ covers the contiguous slice $[\ell b, \min((\ell + 1)b, n))$, ensuring 100% key coverage even when $n$ is not divisible by $b$.

### 3.2 Six Path-Relinking Strategies

| ID | Enum | Strategy | Behavior |
| :---: | :--- | :--- | :--- |
| `0` | `PR_ONE_WAY` | One-way | Greedy internal path $x^s \to x^g$ ($d - 1$ steps). |
| `1` | `PR_BACK_FORTH` | Back-and-Forth | Evaluates both $x^s \to x^g$ and $x^g \to x^s$, keeping the best visited solution. |
| `2` | `PR_MIXED` | Mixed | Alternates greedy moves from both ends ($s_A \to s_B$, $s_B \to s_A$) until meeting in the middle. |
| `3` | `PR_GRAPR` | GRAPR | Randomized greedy One-way selecting from an RCL of the top $\lceil 0.3 |\Delta| \rceil$ moves. |
| `4` | `PR_TRUNCATED` | Truncated | Greedy One-way stopped after $\max(1, \lceil 0.5 d \rceil)$ moves. |
| `5` | `PR_EXTERNAL` | External | Greedy external path moving away from $x^g$ ($x_k \leftarrow \text{clamp}(1.0 - x_k^g, 0, 0.999999)$) for $d$ steps. |

### 3.3 Pool Submission & Online Q-Learning in `IPR`

- **Pool Filter**: Submits $x^*_{\text{path}}$ to `UpdatePoolSolutions` **only if** $f(x^*_{\text{path}}) < \min(f(x^s), f(x^g))$ (in multi-objective Pareto policies `poolUpdateMethod > 0`, also allows non-dominated intermediate solutions relative to both $x^s$ and $x^g$).
- **YAML Configuration**: Reads $\alpha_b$ and `typePR` from `param-offline.yaml` / `param-online.yaml` (with safe defaults if omitted).
- **Online (`control_mode: 1`)**: Controls an 18-state space ($\alpha \in \{0.05, 0.10, 0.20\} \times \text{typePR} \in \{0, \dots, 5\}$) with binary reward (evaluated when `numDiff > 0`):

$$r_t = \begin{cases} 1, & \text{if } f(x^*_{\text{path}}) < \min(f(x^s), f(x^g)), \\ 0, & \text{otherwise.} \end{cases}$$

---

## 4. Multi-Objective Scalarization & Reference Point Sync

All multi-objective scalarizers follow the canonical **minimization** convention (maximization objectives are negated by the problem decoder) and normalize raw objective vectors using the Ideal ($z^*$) and Nadir ($z^{\text{nad}}$) reference points:

$$d_i = w_i \cdot \max\!\left(0.0, \; \frac{f_i(x) - z^*_i}{\max(10^{-9}, \; z^{\text{nad}}_i - z^*_i)}\right)$$

1. **`Tchebycheff` (`NormalizedWeightedTchebycheff`)**:
   $$F(x) = \max_{i} d_i + 10^{-4} \sum_{i} \frac{\max(0.0, \; f_i(x) - z^*_i)}{\max(10^{-9}, \; z^{\text{nad}}_i - z^*_i)}$$
2. **`WeightedSum` (`WeightedSumScalarizer`)**:
   $$F(x) = \sum_{i} w_i \cdot f_i(x)$$
3. **`Gini_Coefficient` (`GiniScalarizer`)**:
   Minimizes mean normalized weighted regret combined with Gini inequality across objectives (Sen welfare form, singularity-free and Pareto-monotonic):
   $$F(x) = \bar{d} \cdot (1 + G(d)) = \frac{1}{M}\sum_{i=0}^{M-1} d_i + \frac{1}{2 M^2} \sum_{i=0}^{M-1} \sum_{j=0}^{M-1} |d_i - d_j|$$
4. **`Lexicographic_MinMax` (`LexicographicMinMaxScalarizer`)**:
   Sorts normalized weighted regrets in descending order $d_{(0)} \ge d_{(1)} \ge \dots \ge d_{(M-1)}$ and aggregates them with geometric decay $\gamma = \text{lexicographic\_decay}$ (default `0.05`) plus a Pareto tie-breaking regularization tail:
   $$F(x) = \sum_{r=0}^{M-1} \gamma^{r} d_{(r)} + \frac{10^{-6}}{M} \sum_{r=1}^{M-1} d_{(r)}$$

### Anti-Drift Reference Point Management
- **Two-Pass Pool Initialization**: `CreatePoolSolutions` first decodes all initial candidates to consolidate non-degenerate $z^*$ and $z^{\text{nad}}$ bounds (ignoring penalized outliers $\ge 10^{12}$), and then re-scalarizes all solutions under the unified bounds.
- **Exponential Pool-Nadir Smoothing & `rescalarizePool`**: During optimization, the monitor thread tracks $z^*$ improvements and smooths $z^{\text{nad}}$ from the non-dominated elite pool ($0.8 z^{\text{nad}} + 0.2 z^{\text{nad}}_{\text{pool}}$), invoking `SolverContext::rescalarizePool` whenever reference points shift so no stale `ofv` survives in `SOLVER_POOL`.

---

## 5. Elite Pool Diversity Policies (`poolUpdateMethod`)

Every candidate submitted to `UpdatePoolSolutions` first undergoes a **lock-free atomic pre-filter** (exclusively for single-objective problems or Policy `0`): when the pool is full and $f(s) \ge f(\text{Pool}[P - 1])$ (`ctx.getWorstPoolOfv()`), the candidate returns immediately without acquiring `pool_lock`. Inside `#pragma omp critical(pool_lock)`, candidates must pass a **Global Guardian Filter** (`IsDuplicateOrDominated`) that rejects objective/OFV clones ($|\Delta| \le 10^{-9}$) and strictly Pareto-dominated solutions ($M > 1$). Accepted candidates update `SOLVER_POOL` (capacity $P = \text{sizePool}$ for $M=1$, or $P = 2 \cdot \text{sizePool}$ for $M > 1$) under one of three policies:

- **`0` — Bottom-Half Rank + Min-Max Cosine Similarity Replacement (`RKO v3b`, Default)**: If $f(s) < f(\text{Pool}[P-1])$, restricts replacement candidates to the **bottom half** $C = \{i \ge \lfloor P / 2 \rfloor : f(\text{Pool}[i]) > f(s)\}$ and replaces the candidate maximizing $\text{score}(i) = 0.5 \cdot \frac{(i + 1) - \lfloor P/2 \rfloor}{P - \lfloor P/2 \rfloor} + 0.5 \cdot \widetilde{\cos}(s.\text{rk}, \text{Pool}[i].\text{rk})$ (min-max rescaled cosine similarity over $C$), inserting $s$ in sorted position in $O(P)$ while preventing initial random solutions from lingering in the tail of the pool.
- **`1` — NSGA-II Pareto Ranking & Crowding Distance**: Merges $\text{Pool} \cup \{s\}$, performs Fast Non-Dominated Sorting ($\mathcal{F}_1, \mathcal{F}_2, \dots$) and Crowding Distance assignment, and retains the top $P$ individuals (bypassing the lock-free scalar pre-filter so Rank-1 trade-offs are never dropped).
- **`2` — Spatial Frontier Niche Geometry ($M \ge 2$)**: Projects solutions onto the chord connecting extreme Pareto anchors $(E_0, E_1)$, partitioning $[0, 1]$ into $K = 5$ niches of capacity $C = \lceil P / K \rceil$. Under-populated niches evict the worst orthogonal-distance point from overcrowded niches to fill gaps along the Pareto front.
