#pragma once

#include <filesystem>
#include <span>
#include <string>
#include <string_view>

#include "rkolib/core/data.hpp"

namespace rkolib::utils {

/// @brief Aggregated summary of optimization runs for CSV persistence.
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

// Imprime o sumário no terminal
void WriteSolutionScreen(std::span<const std::string> algorithms,
                         const core::TSol &s, double time_best,
                         double time_total, std::string_view instance,
                         int dimension);

// Salva o log detalhado da melhor solução (Random Keys incluídas)
void WriteSolution(std::span<const std::string> algorithms, const core::TSol &s,
                   double time_best, double time_total,
                   std::string_view instance, int dimension,
                   const std::filesystem::path &out_dir = "results");

// Salva a linha de estatísticas consolidadas em CSV (Mono-objetivo)
void WriteResults(const RunResultSummary &summary);

// Salva a linha de estatísticas consolidadas em CSV (Multi-objetivo)
void WriteMultiObjectiveResults(const RunResultSummary &summary);

// Imprime o Pool de Soluções detalhado no terminal
void PrintPoolSolutions(std::span<const core::TSol> pool, int dimension);

// Salva o Pool de Soluções detalhado em arquivo dedicado
void WritePoolSolutions(std::span<const std::string> algorithms,
                        std::span<const core::TSol> pool,
                        std::string_view instance, int dimension,
                        const std::filesystem::path &out_dir = "results");

void WriteConvergenceLog(std::span<const core::ConvergencePoint> history,
                         const std::filesystem::path &out_dir = "results");

} // namespace rkolib::utils
