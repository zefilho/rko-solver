#pragma once

#include "rkolib/core/context.hpp"
#include "rkolib/core/data.hpp"
#include "rkolib/core/solver.hpp"

namespace rkolib::mh {

/**
 * Method: ALNS
 * Description: Adaptive Large Neighborhood Search in the random-key space
 * with adaptive destroy/repair operator weights, relative-temperature
 * simulated annealing acceptance, selective RVND, and cycle-based Q-Learning.
 */
void ALNS(const rkolib::core::TRunData &runData, rkolib::RkoSolver &solver);

} // namespace rkolib::mh

