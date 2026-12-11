#pragma once

#include "rkolib/core/context.hpp"
#include "rkolib/core/data.hpp"
#include "rkolib/core/solver.hpp"

namespace rkolib::mh {

/**
 * Method: EDA
 * Description: Estimation of Distribution Algorithm in the random-key space
 * adapting Edge Histogram-Based Sampling with Template (EHBSA/WT) over sparse
 * O(n) adjacency lists, periodic elite-pool injection, RVND, and Q-Learning.
 */
void EDA(const rkolib::core::TRunData &runData, rkolib::RkoSolver &solver);

} // namespace rkolib::mh

