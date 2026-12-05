#include "rkolib/utils/io.hpp"

#include <algorithm>
#include <filesystem>
#include <format>
#include <fstream>
#include <iostream>
#include <string_view>

namespace fs = std::filesystem;

namespace rkolib::utils {

namespace {

[[nodiscard]] std::string
JoinAlgorithms(std::span<const std::string> algorithms) {
  std::string result;
  for (size_t i = 0; i < algorithms.size(); ++i) {
    result += algorithms[i];
    if (i + 1 < algorithms.size()) {
      result += " | ";
    }
  }
  return result;
}

void EnsureDirectoryExists(const fs::path &path) {
  if (!path.empty() && !fs::exists(path)) {
    fs::create_directories(path);
  }
}

void WritePipeSeparatedValues(std::ofstream &file,
                              std::span<const double> values) {
  for (size_t i = 0; i < values.size(); ++i) {
    file << std::format("{:.6f}", values[i]);
    if (i + 1 < values.size()) {
      file << "|";
    }
  }
}

} // namespace

void PrintPoolSolutions(std::span<const core::TSol> pool, int dimension) {
  std::cout << "\n╔════════════════════════════════════════════════════════╗\n"
            << "║                 POOL SOLUTIONS (ELITE)                 ║\n"
            << "╚════════════════════════════════════════════════════════╝\n";
  std::cout << "Pool Size: " << pool.size() << "\n";

  for (size_t idx = 0; idx < pool.size(); ++idx) {
    const auto &sol = pool[idx];
    const std::string_view mh = sol.nameMH.empty() ? std::string_view{"Init"} : std::string_view{sol.nameMH};

    std::cout << std::format(
        "\n[#{:02d}] OFV: {:.6f} | MH: {} | Best time: {:.3f}s\n", idx + 1,
        sol.ofv, mh, sol.best_time);

    std::cout << "  Objs: [ ";
    for (double val : sol.objs) {
      std::cout << std::format("{:.6f} ", val);
    }
    std::cout << "]\n";

    std::cout << "  RK:   ";
    const int rk_limit = std::min(dimension, static_cast<int>(sol.rk.size()));
    for (int i = 0; i < rk_limit; ++i) {
      std::cout << std::format("{:.3f} ", sol.rk[i]);
    }
    std::cout << "\n";
  }
  std::cout << "══════════════════════════════════════════════════════════\n";
}

void WritePoolSolutions(std::span<const std::string> algorithms,
                        std::span<const core::TSol> pool,
                        std::string_view instance, int dimension,
                        const fs::path &out_dir) {
  EnsureDirectoryExists(out_dir);
  const fs::path filepath = out_dir / "Pool_Solutions_RKO.txt";

  std::ofstream pool_file(filepath, std::ios::app);
  if (!pool_file.is_open()) {
    std::cerr << "\n[Erro FATAL] Nao foi possivel abrir o arquivo: " << filepath
              << "\n";
    return;
  }

  pool_file << "\n\n==========================================================\n";
  pool_file << "Instance: " << instance << "\n";
  pool_file << "RKO: " << JoinAlgorithms(algorithms) << "\n";
  pool_file << "Pool Size: " << pool.size() << "\n";
  pool_file << "----------------------------------------------------------\n";

  for (size_t idx = 0; idx < pool.size(); ++idx) {
    const auto &sol = pool[idx];
    const std::string_view mh = sol.nameMH.empty() ? std::string_view{"Init"} : std::string_view{sol.nameMH};

    pool_file << std::format(
        "[#{:02d}] OFV: {:.6f} | MH: {} | Best time: {:.3f}s\n", idx + 1,
        sol.ofv, mh, sol.best_time);

    pool_file << "Objs: [ ";
    for (double val : sol.objs) {
      pool_file << std::format("{:.6f} ", val);
    }
    pool_file << "]\n";

    pool_file << "RK: ";
    const int rk_limit = std::min(dimension, static_cast<int>(sol.rk.size()));
    for (int i = 0; i < rk_limit; ++i) {
      pool_file << std::format("{:.3f} ", sol.rk[i]);
    }
    pool_file
        << "\n----------------------------------------------------------\n";
  }
}

void WriteSolutionScreen(std::span<const std::string> algorithms,
                         const core::TSol &s, double time_best,
                         double time_total, std::string_view instance,
                         int dimension) {
  std::cout << "\n\n========================================\n";
  std::cout << "RKO: " << JoinAlgorithms(algorithms) << "\n";
  std::cout << "Best MH: " << s.nameMH << "\n";
  std::cout << "Instance: " << instance << "\n";

  std::cout << "Sol (RK): ";
  const int rk_limit = std::min(dimension, static_cast<int>(s.rk.size()));
  for (int i = 0; i < rk_limit; ++i) {
    std::cout << std::format("{:.3f} ", s.rk[i]);
  }

  std::cout << std::format("\nOFV: {:.5f}", s.ofv);
  std::cout << std::format("\nTotal time: {:.3f}s", time_total);
  std::cout << std::format("\nBest time: {:.3f}s\n", time_best);
  std::cout << "========================================\n\n";
}

void WriteSolution(std::span<const std::string> algorithms, const core::TSol &s,
                   double time_best, double time_total,
                   std::string_view instance, int dimension,
                   const fs::path &out_dir) {
  EnsureDirectoryExists(out_dir);
  const fs::path filepath = out_dir / "Solutions_RKO.txt";

  std::ofstream sol_file(filepath, std::ios::app);
  if (!sol_file.is_open()) {
    std::cerr << "\n[Erro FATAL] Nao foi possivel abrir o arquivo: " << filepath
              << "\n";
    return;
  }

  sol_file << "\n\nInstance: " << instance << "\n";
  sol_file << "RKO: " << JoinAlgorithms(algorithms) << "\n";

  sol_file << "Sol: ";
  const int rk_limit = std::min(dimension, static_cast<int>(s.rk.size()));
  for (int i = 0; i < rk_limit; ++i) {
    sol_file << std::format("{:.3f} ", s.rk[i]);
  }

  sol_file << std::format("\nOFV: {:.6f}\n", s.ofv);
  sol_file << std::format("Best time: {:.3f}s\n", time_best);
  sol_file << std::format("Total time: {:.3f}s\n", time_total);
}

void WriteResults(const RunResultSummary &summary) {
  EnsureDirectoryExists(summary.out_dir);
  const fs::path filepath = summary.out_dir / "Results_RKO.csv";

  const bool is_new_file = !fs::exists(filepath);
  std::ofstream file(filepath, std::ios::app);
  if (!file.is_open()) {
    std::cerr << "\n[Erro FATAL] Nao foi possivel abrir o arquivo: " << filepath
              << "\n";
    return;
  }

  if (is_new_file) {
    file << "Instance,Algorithms,Num_Runs,All_OFVs...,Best_OFV,Average_OFV,"
            "Best_Time,Total_Time\n";
  }

  file << summary.instance << "," << JoinAlgorithms(summary.algorithms) << ","
       << summary.all_ofvs.size() << ",";
  WritePipeSeparatedValues(file, summary.all_ofvs);
  file << std::format(",{:.6f},{:.6f},{:.3f},{:.3f}\n", summary.best_ofv,
                      summary.avg_ofv, summary.best_time, summary.total_time);
}

void WriteMultiObjectiveResults(const RunResultSummary &summary) {
  EnsureDirectoryExists(summary.out_dir);
  const fs::path filepath = summary.out_dir / "Results_MO_RKO.csv";

  const bool is_new_file = !fs::exists(filepath);
  std::ofstream file(filepath, std::ios::app);
  if (!file.is_open()) {
    std::cerr << "\n[Erro FATAL] Nao foi possivel abrir o arquivo: " << filepath
              << "\n";
    return;
  }

  if (is_new_file) {
    file << "Instance,Algorithms,Num_Runs,All_Scalar_OFVs,Best_Scalar_OFV,"
            "Real_Objectives,Average_Scalar_OFV,Best_Time,Total_Time\n";
  }

  file << summary.instance << "," << JoinAlgorithms(summary.algorithms) << ","
       << summary.all_ofvs.size() << ",";
  WritePipeSeparatedValues(file, summary.all_ofvs);
  file << "," << std::format("{:.6f}", summary.best_ofv) << ",";
  WritePipeSeparatedValues(file, summary.real_objs);
  file << std::format(",{:.6f},{:.3f},{:.3f}\n", summary.avg_ofv,
                      summary.best_time, summary.total_time);
}

void WriteConvergenceLog(std::span<const core::ConvergencePoint> history,
                         const fs::path &out_dir) {
  std::cout << "[Info] Escrevendo log de convergencia...\n";
  EnsureDirectoryExists(out_dir);
  std::ofstream file(out_dir / "Convergence_Log.csv");

  file << "Time,MH,OFV\n";
  for (const auto &point : history) {
    file << std::format("{:.4f},{},{:.6f}\n", point.timestamp, point.mh_name,
                        point.ofv);
  }
}

} // namespace rkolib::utils
