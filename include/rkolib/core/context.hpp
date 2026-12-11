/**
 * RKO Library - Solver Context Singleton
 * Centralizes shared state without global variables
 */

#pragma once

#include <algorithm>
#include <atomic>
#include <chrono>
#include <limits>
#include <omp.h>
#include <random>
#include <ranges>
#include <vector>

#include "rkolib/core/data.hpp"
#include "rkolib/core/exceptions.hpp"
#include "rkolib/core/rng.hpp"
#include "rkolib/core/scalarizer.hpp" // Para IScalarizer

namespace rkolib::core {

/**
 * @brief Wrapper alinhado em 64 bytes (Cache Line) para evitar False Sharing
 * entre threads OpenMP que sorteiam chaves aleatórias simultaneamente.
 */
struct alignas(64) PaddedRng {
  Xoshiro256pp engine;
};
static_assert(sizeof(PaddedRng) == 64);

struct ThreadCopyInfo {
  int copy_index = 1; // 1-based copy index for this MH (1..copy_total)
  int copy_total = 1; // Total copies of this MH active in the run
};

/**
 * @brief Thread-safe singleton that holds shared solver state
 */
class SolverContext {
public:
  // -------------------------------------------------------------------------
  // SINGLETON ACCESS
  // -------------------------------------------------------------------------
  static SolverContext &instance() {
    static SolverContext instance;
    return instance;
  }

  SolverContext(const SolverContext &) = delete;
  SolverContext &operator=(const SolverContext &) = delete;
  SolverContext(SolverContext &&) = delete;
  SolverContext &operator=(SolverContext &&) = delete;

  // -------------------------------------------------------------------------
  // SHARED STATE ACCESSORS
  // -------------------------------------------------------------------------

  Xoshiro256pp &getRng() {
    if (const int thread_id = omp_get_thread_num();
        thread_id >= 0 && thread_id < static_cast<int>(rngs_.size())) {
      return rngs_[thread_id].engine;
    }
    return rngs_[0].engine;
  }

  void setSeed(unsigned int baseSeed, int min_threads = 32) {
    // Garante cobertura mesmo se omp_set_num_threads(numActiveMethods_)
    // for maior que omp_get_max_threads()
    int max_threads = std::max(omp_get_max_threads(), min_threads);

    if (rngs_.size() < static_cast<size_t>(max_threads)) {
      rngs_.resize(max_threads);
    }

    for (int i = 0; i < max_threads; ++i) {
      // Doc v3b Sec. 3.1: seed_run + 1 + thread_id expanded by SplitMix64
      const uint64_t thread_seed =
          static_cast<uint64_t>(baseSeed) + 1ULL + static_cast<uint64_t>(i);
      rngs_[i].engine.seed(thread_seed);
    }
  }

  std::atomic<bool> &getStopFlag() { return stopExecution_; }

  std::vector<TSol> &getPool() { return pool_; }
  [[nodiscard]] const std::vector<TSol> &getPool() const { return pool_; }

  void resetStopFlag() { stopExecution_.store(false, std::memory_order_relaxed); }

  void signalStop() { stopExecution_.store(true, std::memory_order_relaxed); }

  void setCycleBudget(double cycle_start_sec, double cycle_duration_sec) {
    cycleStartTime_.store(cycle_start_sec, std::memory_order_relaxed);
    cycleDuration_.store(cycle_duration_sec, std::memory_order_relaxed);
    cycleDeadline_.store(cycle_start_sec + cycle_duration_sec,
                         std::memory_order_relaxed);
  }

  void clearCycleBudget() {
    cycleStartTime_.store(0.0, std::memory_order_relaxed);
    cycleDuration_.store(0.0, std::memory_order_relaxed);
    cycleDeadline_.store(0.0, std::memory_order_relaxed);
  }

  [[nodiscard]] double getCycleDuration() const {
    return cycleDuration_.load(std::memory_order_relaxed);
  }

  [[nodiscard]] double getCycleDeadline() const {
    return cycleDeadline_.load(std::memory_order_relaxed);
  }

  [[nodiscard]] bool shouldStop() const {
    if (stopExecution_.load(std::memory_order_relaxed)) {
      return true;
    }
    const double deadline = cycleDeadline_.load(std::memory_order_relaxed);
    if (deadline > 0.0) {
      const auto now_sec =
          std::chrono::duration<double>(
              std::chrono::steady_clock::now().time_since_epoch())
              .count();
      return now_sec >= deadline;
    }
    return false;
  }

  void setRunStartTime(double t) { runStartTime_ = t; }
  [[nodiscard]] double getRunStartTime() const { return runStartTime_; }

  // -------------------------------------------------------------------------
  // POOL MANAGEMENT & MULTI-OBJECTIVE RESCALARIZATION
  // -------------------------------------------------------------------------

  void refreshPoolAtomics(size_t targetCapacity) {
    if (pool_.empty()) {
      poolFull_.store(false, std::memory_order_relaxed);
      worstPoolOfv_.store(std::numeric_limits<double>::infinity(),
                          std::memory_order_relaxed);
      return;
    }
    const bool is_full = (targetCapacity > 0 && pool_.size() >= targetCapacity);
    poolFull_.store(is_full, std::memory_order_relaxed);
    worstPoolOfv_.store(pool_.back().ofv, std::memory_order_relaxed);
  }

  [[nodiscard]] bool isPoolFull() const {
    return poolFull_.load(std::memory_order_relaxed);
  }

  [[nodiscard]] double getWorstPoolOfv() const {
    return worstPoolOfv_.load(std::memory_order_relaxed);
  }

  void initializePool(size_t size) {
    pool_.clear();
    pool_.resize(size);
    poolTargetCapacity_ = size;
    poolFull_.store(false, std::memory_order_relaxed);
    worstPoolOfv_.store(std::numeric_limits<double>::infinity(),
                        std::memory_order_relaxed);
  }

  void clearPool() {
    pool_.clear();
    poolTargetCapacity_ = 0;
    poolFull_.store(false, std::memory_order_relaxed);
    worstPoolOfv_.store(std::numeric_limits<double>::infinity(),
                        std::memory_order_relaxed);
  }

  // Ordena o Pool garantindo o invariante: pool_[0] é sempre a melhor solução (menor ofv)
  void sortPool() {
    std::ranges::sort(pool_, {}, &TSol::ofv);
    refreshPoolAtomics(poolTargetCapacity_ > 0 ? poolTargetCapacity_ : pool_.size());
  }

  // Re-evaluates all solutions in the Pool with updated Ideal/Nadir bounds
  // without re-running the Decoder, then re-sorts so pool_[0] is the leader.
  void rescalarizePool(IScalarizer &scalarizer,
                       const std::vector<double> &lambda,
                       const std::vector<double> &idealPoint,
                       const std::vector<double> &nadirPoint) {
    if (pool_.empty()) {
      return;
    }

    for (auto &s : pool_) {
      if (!s.objs.empty()) {
        s.ofv = scalarizer.scalarize(s, lambda, idealPoint, nadirPoint);
      }
    }
    sortPool();
  }

  void setThreadCopyLayout(std::vector<ThreadCopyInfo> layout) {
    threadCopyLayout_ = std::move(layout);
  }

  [[nodiscard]] ThreadCopyInfo getCurrentThreadCopyInfo() const noexcept {
    const int tid = omp_get_thread_num();
    if (tid >= 0 && tid < static_cast<int>(threadCopyLayout_.size())) {
      return threadCopyLayout_[static_cast<size_t>(tid)];
    }
    return {};
  }

  [[nodiscard]] TSol getBestSolution() const {
    if (pool_.empty()) {
      throw PoolException("Elite solution pool is empty.");
    }
    return pool_[0];
  }

private:
  SolverContext() = default;
  ~SolverContext() = default;

  std::vector<PaddedRng> rngs_;
  std::atomic<bool> stopExecution_{false};
  std::atomic<double> cycleStartTime_{0.0};
  std::atomic<double> cycleDuration_{0.0};
  std::atomic<double> cycleDeadline_{0.0};
  std::atomic<double> worstPoolOfv_{std::numeric_limits<double>::infinity()};
  std::atomic<bool> poolFull_{false};
  size_t poolTargetCapacity_ = 0;
  std::vector<TSol> pool_;
  std::vector<ThreadCopyInfo> threadCopyLayout_;
  double runStartTime_ = 0.0;
};

[[nodiscard]] inline double GetEffectiveCycleTime(const TRunData &runData) {
  const double tc = SolverContext::instance().getCycleDuration();
  return (tc > 0.0) ? tc
                    : (static_cast<double>(runData.MAXTIME) * runData.restart);
}

// -------------------------------------------------------------------------
// CONVENIENCE MACROS (Backward compatibility)
// -------------------------------------------------------------------------
#define SOLVER_RNG rkolib::core::SolverContext::instance().getRng()
#define SOLVER_STOP rkolib::core::SolverContext::instance().getStopFlag()
#define SOLVER_POOL rkolib::core::SolverContext::instance().getPool()
#define SOLVER_SHOULD_STOP rkolib::core::SolverContext::instance().shouldStop()

} // namespace rkolib::core