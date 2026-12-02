#pragma once

#include <stdexcept>
#include <string>

namespace rkolib::core {

/// @brief Base exception class for all RKOSolver errors.
class RkoSolverException : public std::runtime_error {
public:
  using std::runtime_error::runtime_error;
};

/// @brief Thrown when YAML, CLI, or solver configuration is invalid.
class ConfigurationException : public RkoSolverException {
public:
  using RkoSolverException::RkoSolverException;
};

/// @brief Thrown when dynamic problem plugin loading or symbol lookup fails.
class PluginException : public RkoSolverException {
public:
  using RkoSolverException::RkoSolverException;
};

/// @brief Thrown when reading or parsing a problem instance file fails.
class ProblemIoException : public RkoSolverException {
public:
  using RkoSolverException::RkoSolverException;
};

/// @brief Thrown when an invalid operation is attempted on the elite pool.
class PoolException : public RkoSolverException {
public:
  using RkoSolverException::RkoSolverException;
};

} // namespace rkolib::core

