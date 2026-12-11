#pragma once

#include "rkolib/core/context.hpp"
#include "rkolib/core/data.hpp"
#include "rkolib/core/solver.hpp"

namespace rkolib::mh {

/**
 * Method: AILS2 (registered as "AILS-II")
 * Description: Adaptive Iterated Local Search II in the random-key space with
 * broken-adjacency target-distance perturbation control, moving-average
 * acceptance threshold, window-based Q-Learning, and elite-pool restart.
 */
void AILS2(const rkolib::core::TRunData &runData, rkolib::RkoSolver &solver);

} // namespace rkolib::mh

