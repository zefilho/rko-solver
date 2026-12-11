/**
 * RKO Library - Elegant Solver Implementation
 */

#include "rkolib/core/solver.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <charconv>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <numeric>
#include <optional>
#include <ranges>
#include <span>
#include <sstream>
#include <unordered_map>

#include <CLI/CLI.hpp>
#include <omp.h>
#include <yaml-cpp/yaml.h>

#include "rkolib/core/context.hpp"
#include "rkolib/core/exceptions.hpp"
#include "rkolib/core/method.hpp"
#include "rkolib/mh/aco.hpp"
#include "rkolib/mh/ails2.hpp"
#include "rkolib/mh/alns.hpp"
#include "rkolib/mh/brkga.hpp"
#include "rkolib/mh/brkga_cs.hpp"
#include "rkolib/mh/de.hpp"
#include "rkolib/mh/eda.hpp"
#include "rkolib/mh/eils.hpp"
#include "rkolib/mh/ga.hpp"
#include "rkolib/mh/grasp.hpp"
#include "rkolib/mh/ils.hpp"
#include "rkolib/mh/ipr.hpp"
#include "rkolib/mh/multistart.hpp"
#include "rkolib/mh/pso.hpp"
#include "rkolib/mh/sa.hpp"
#include "rkolib/mh/ts.hpp"
#include "rkolib/mh/vns.hpp"
#include "rkolib/utils/io.hpp"

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <Windows.h>
#else
#include <dlfcn.h>
#endif

namespace rkolib {

namespace {

[[nodiscard]] std::optional<int> ParsePositiveInt(std::string_view token) {
  int value = 0;
  const char *begin = token.data();
  const char *end = begin + token.size();
  const auto [ptr, ec] = std::from_chars(begin, end, value);
  if (ec != std::errc{} || ptr != end || value <= 0) {
    return std::nullopt;
  }
  return value;
}

[[nodiscard]] std::optional<std::pair<std::string, int>>
ParseMetaheuristicEntry(const YAML::Node &mh_node) {
  if (mh_node.IsScalar()) {
    const std::string raw = mh_node.as<std::string>();
    std::istringstream iss(raw);
    std::string name;
    std::string count_tok;
    std::string extra;

    if (!(iss >> name)) {
      std::cerr << "[Warning] Entrada vazia em 'metaheuristics' no YAML.\n";
      return std::nullopt;
    }
    if (!(iss >> count_tok)) {
      return std::pair<std::string, int>{name, 1};
    }
    if (iss >> extra) {
      std::cerr << "[Warning] Formato invalido em 'metaheuristics': '" << raw
                << "' (esperado 'MH' ou 'MH N').\n";
      return std::nullopt;
    }
    const auto count = ParsePositiveInt(count_tok);
    if (!count.has_value()) {
      std::cerr << "[Warning] Multiplicidade invalida para '" << name << "': '"
                << count_tok << "' (esperado inteiro >= 1).\n";
      return std::nullopt;
    }
    return std::pair<std::string, int>{name, *count};
  }

  if (mh_node.IsMap() && mh_node.size() == 1) {
    const auto it = mh_node.begin();
    if (!it->first.IsScalar() || !it->second.IsScalar()) {
      std::cerr << "[Warning] Entrada mapa invalida em 'metaheuristics'.\n";
      return std::nullopt;
    }
    const std::string name = it->first.as<std::string>();
    const std::string count_tok = it->second.as<std::string>();
    const auto count = ParsePositiveInt(count_tok);
    if (!count.has_value()) {
      std::cerr << "[Warning] Multiplicidade invalida para '" << name << "': '"
                << count_tok << "' (esperado inteiro >= 1).\n";
      return std::nullopt;
    }
    return std::pair<std::string, int>{name, *count};
  }

  std::cerr << "[Warning] Tipo YAML nao suportado em 'metaheuristics'.\n";
  return std::nullopt;
}

[[nodiscard]] std::unique_ptr<core::IScalarizer>
CreateScalarizerFromConfig(std::string_view method, const YAML::Node &config) {
  if (method == "WeightedSum") {
    return std::make_unique<core::WeightedSumScalarizer>();
  }
  if (method == "Gini_Coefficient") {
    return std::make_unique<core::GiniScalarizer>();
  }
  if (method == "Lexicographic_MinMax") {
    double decay = 0.05;
    if (config["lexicographic_decay"]) {
      decay = config["lexicographic_decay"].as<double>(0.05);
    }
    return std::make_unique<core::LexicographicMinMaxScalarizer>(decay);
  }
  return std::make_unique<core::NormalizedWeightedTchebycheff>();
}

void ExtractPoolNadir(std::span<const core::TSol> pool, int n_obj,
                      std::vector<double> &pool_nadir, bool &valid_pool) {
  for (const auto &s : pool) {
    if (static_cast<int>(s.objs.size()) != n_obj) {
      continue;
    }
    valid_pool = true;
    for (int k = 0; k < n_obj; ++k) {
      pool_nadir[k] = std::max(pool_nadir[k], s.objs[k]);
    }
  }
}

[[nodiscard]] bool UpdateNadirFromElitePool(std::span<const core::TSol> pool,
                                            int n_obj,
                                            std::span<const double> ideal_point,
                                            std::vector<double> &nadir_point,
                                            bool &bounds_initialized) {
  if (pool.empty()) {
    return false;
  }

  std::vector<double> pool_nadir(n_obj, -1.0e15);
  bool valid_pool = false;
  ExtractPoolNadir(pool, n_obj, pool_nadir, valid_pool);
  if (!valid_pool) {
    return false;
  }

  bool changed = false;
  for (int k = 0; k < n_obj; ++k) {
    if (pool_nadir[k] <= ideal_point[k] + 1e-6) {
      pool_nadir[k] = ideal_point[k] + 1.0;
    }
    const double range =
        std::max(1e-9, std::abs(nadir_point[k] - ideal_point[k]));
    if (!bounds_initialized ||
        (std::abs(pool_nadir[k] - nadir_point[k]) / range) > 0.005) {
      nadir_point[k] = bounds_initialized
                           ? (0.8 * nadir_point[k] + 0.2 * pool_nadir[k])
                           : pool_nadir[k];
      changed = true;
    }
  }
  bounds_initialized = true;
  return changed;
}

} // namespace

// -------------------------------------------------------------------------
// CONSTRUCTOR & DESTRUCTOR
// -------------------------------------------------------------------------
RkoSolver::RkoSolver() { initializeRegistry(); }

RkoSolver::~RkoSolver() {
  cleanup();
  unloadProblemLibrary();
}

// -------------------------------------------------------------------------
// INITIALIZATION
// -------------------------------------------------------------------------
void RkoSolver::initializeRegistry() {
  algorithm_registry_ = {{"BRKGA", mh::BRKGA},
                         {"SA", mh::SA},
                         {"GRASP", mh::GRASP},
                         {"ILS", mh::ILS},
                         {"VNS", mh::VNS},
                         {"PSO", mh::PSO},
                         {"GA", mh::GA},
                         {"ALNS", mh::ALNS},
                         {"BRKGA-CS", mh::BRKGA_CS},
                         {"MultiStart", mh::MultiStart},
                         {"IPR", mh::IPR},
                         {"DE", mh::DE},
                         {"TS", mh::TS},
                         {"ACO", mh::ACO},
                         {"EILS", mh::EILS},
                         {"EDA", mh::EDA},
                         {"AILS-II", mh::AILS2},
                         {"AILS2", mh::AILS2}};
}

// -------------------------------------------------------------------------
// ARGUMENT PARSING
// -------------------------------------------------------------------------
void RkoSolver::parseArguments(int argc, char *argv[]) {
  CLI::App app{"RKO Library - Optimization Solver"};

  app.add_option("-i,--instance", config_.instance_path,
                 "Path to instance file")
      ->required()
      ->check(CLI::ExistingFile);

  app.add_option("-t,--time", config_.run_data.MAXTIME,
                 "Max execution time (seconds)")
      ->required();

  app.add_option("-c,--config", config_.config_path,
                 "Path to configuration file")
      ->check(CLI::ExistingFile);

  app.add_option("-p,--plugin", config_.problem_lib_path,
                 "Path to problem plugin (.so / .dll)")
      ->required()
      ->check(CLI::ExistingFile);

  app.add_option("-s,--seed", config_.run_data.seed,
                 "Random seed (0 = clock)");

  try {
    app.parse(argc, argv);
  } catch (const CLI::ParseError &e) {
    app.exit(e);
    throw;
  }
}

// -------------------------------------------------------------------------
// CONFIGURATION LOADING
// -------------------------------------------------------------------------
void RkoSolver::loadConfiguration(const std::string &configFile) {
  const std::string target_config =
      configFile.empty() ? config_.config_path : configFile;
  YAML::Node config;
  try {
    config = YAML::LoadFile(target_config);
  } catch (const YAML::Exception &e) {
    throw core::ConfigurationException("Erro ao carregar YAML (" +
                                       target_config + "): " + e.what());
  }

  activate_methods_.clear();
  num_active_methods_ = 0;

  if (config["metaheuristics"]) {
    for (const auto &mh_node : config["metaheuristics"]) {
      const auto parsed = ParseMetaheuristicEntry(mh_node);
      if (!parsed.has_value()) {
        continue;
      }
      const auto &[name, count] = *parsed;
      const auto it = std::ranges::find_if(
          algorithm_registry_,
          [&name](const AlgorithmEntry &entry) { return entry.name == name; });
      if (it != algorithm_registry_.end()) {
        const int algo_id =
            static_cast<int>(std::distance(algorithm_registry_.begin(), it));
        for (int c = 0; c < count; ++c) {
          activate_methods_.emplace_back(algo_id);
          num_active_methods_++;
        }
      } else {
        std::cerr << "[Warning] Algoritmo desconhecido no YAML: " << name
                  << std::endl;
      }
    }
  }

  if (num_active_methods_ == 0) {
    throw core::ConfigurationException(
        "Nenhuma meta-heuristica valida configurada em 'metaheuristics'.");
  }

  // Build per-thread copy metadata (copy_index / copy_total) for QTable I/O
  std::unordered_map<int, int> total_by_id;
  for (const int algo_id : activate_methods_) {
    total_by_id[algo_id]++;
  }
  std::unordered_map<int, int> seen_by_id;
  std::vector<core::ThreadCopyInfo> copy_layout;
  copy_layout.reserve(activate_methods_.size());
  for (const int algo_id : activate_methods_) {
    const int copy_idx = ++seen_by_id[algo_id];
    copy_layout.push_back({copy_idx, total_by_id[algo_id]});
  }
  core::SolverContext::instance().setThreadCopyLayout(std::move(copy_layout));

  if (auto settings = config["execution_settings"]) {
    config_.run_data.MAXRUNS = settings["max_runs"].as<int>(1);
    config_.run_data.debug = settings["debug_mode"].as<int>(0);
    config_.run_data.control = settings["control_mode"].as<int>(0);
    if (config_.run_data.seed == 0 && settings["seed"]) {
      config_.run_data.seed = settings["seed"].as<unsigned int>(0);
    }
    config_.run_data.qtableLoad = settings["qtable_load"].as<int>(0);
    config_.run_data.qtableSave = settings["qtable_save"].as<int>(1);
  }

  if (auto params = config["search_parameters"]) {
    config_.run_data.strategy = params["local_search_strategy"].as<int>(1);
    config_.run_data.restart = params["restart_threshold"].as<float>(1.0f);
    config_.run_data.sizePool = params["elite_pool_size"].as<int>(10);
    config_.run_data.tauMinNM = params["tau_min_nm"].as<float>(0.005f);
    config_.run_data.tauMaxNM = params["tau_max_nm"].as<float>(0.20f);
  }

  std::string scalarization_method = "Tchebycheff";
  if (config["scalarization"]) {
    scalarization_method = config["scalarization"].as<std::string>();
  }
  scalarizer_ = CreateScalarizerFromConfig(scalarization_method, config);

  if (config["default_weights"]) {
    config_.default_weights.clear();
    for (const auto &w : config["default_weights"]) {
      config_.default_weights.emplace_back(w.as<double>());
    }
  }

  if (config["pool_update_method"]) {
    config_.run_data.poolUpdateMethod = config["pool_update_method"].as<int>();
  } else if (config["poolUpdateMethod"]) {
    config_.run_data.poolUpdateMethod = config["poolUpdateMethod"].as<int>();
  }

  if (config["ideal_point"]) {
    config_.user_ideal_point.clear();
    for (const auto &v : config["ideal_point"]) {
      config_.user_ideal_point.emplace_back(v.as<double>());
    }
  }

  if (config["nadir_point"]) {
    config_.user_nadir_point.clear();
    for (const auto &v : config["nadir_point"]) {
      config_.user_nadir_point.emplace_back(v.as<double>());
    }
  }

  if (config["fixed_ideal_point"]) {
    config_.fixed_ideal_point = config["fixed_ideal_point"].as<bool>();
  }

  if (config["fixed_nadir_point"]) {
    config_.fixed_nadir_point = config["fixed_nadir_point"].as<bool>(false);
  }

  std::cout << "Scalarization Strategy: " << scalarizer_->getName()
            << std::endl;
}

// -------------------------------------------------------------------------
// PLUGIN LOADING (DYNAMIC LIBRARY)
// -------------------------------------------------------------------------
void RkoSolver::loadProblemData() {
  std::cout << "[Info] Carregando plugin do problema: "
            << config_.problem_lib_path << "...\n";

  using CreateProblemFn = core::IProblem *(*)();
  using DestroyProblemFn = void (*)(core::IProblem *);

  CreateProblemFn create_func = nullptr;
  DestroyProblemFn destroy_func = nullptr;

#ifdef _WIN32
  lib_handle_ = LoadLibraryA(config_.problem_lib_path.c_str());
  if (!lib_handle_) {
    throw core::PluginException("Falha ao carregar a DLL do problema: " +
                                config_.problem_lib_path);
  }

  static_assert(sizeof(FARPROC) == sizeof(CreateProblemFn));
  static_assert(sizeof(FARPROC) == sizeof(DestroyProblemFn));
  create_func = std::bit_cast<CreateProblemFn>(
      GetProcAddress(static_cast<HMODULE>(lib_handle_), "create_problem"));
  destroy_func = std::bit_cast<DestroyProblemFn>(
      GetProcAddress(static_cast<HMODULE>(lib_handle_), "destroy_problem"));
#else
  lib_handle_ = dlopen(config_.problem_lib_path.c_str(), RTLD_NOW | RTLD_LOCAL);
  if (!lib_handle_) {
    throw core::PluginException("Falha ao carregar o .so: " +
                                std::string(dlerror()));
  }

  static_assert(sizeof(void *) == sizeof(CreateProblemFn));
  static_assert(sizeof(void *) == sizeof(DestroyProblemFn));
  create_func = std::bit_cast<CreateProblemFn>(dlsym(lib_handle_, "create_problem"));
  destroy_func =
      std::bit_cast<DestroyProblemFn>(dlsym(lib_handle_, "destroy_problem"));
#endif

  if (!create_func || !destroy_func) {
    unloadProblemLibrary();
    throw core::PluginException(
        "Falha: Funções 'create_problem' ou 'destroy_problem' não encontradas "
        "no plugin.");
  }

  problem_instance_ =
      std::shared_ptr<core::IProblem>(create_func(), destroy_func);

  problem_instance_->setDebugMode(config_.run_data.debug);

  std::cout << "[Info] Lendo instância: " << config_.instance_path << "...\n";
  problem_instance_->load(config_.instance_path);
}

void RkoSolver::unloadProblemLibrary() {
  if (problem_instance_) {
    problem_instance_.reset();
  }

  if (lib_handle_) {
#ifdef _WIN32
    FreeLibrary(static_cast<HMODULE>(lib_handle_));
#else
    dlclose(lib_handle_);
#endif
    lib_handle_ = nullptr;
  }
}

// -------------------------------------------------------------------------
// MAIN EXECUTION LOOP
// -------------------------------------------------------------------------
void RkoSolver::run() {
  validateConfiguration();
  loadProblemData();
  initializeStatistics();

  std::cout << "\n╔════════════════════════════════════════════════════════╗\n";
  std::cout << "║              RKO Solver - Optimization Framework       ║\n";
  std::cout << "╚════════════════════════════════════════════════════════╝\n";
  std::cout << "\n[Info] Instance: " << config_.instance_path
            << "\n[Info] Methods:  " << num_active_methods_
            << "\n[Info] Runs:     " << config_.run_data.MAXRUNS
            << "\n[Info] Time Limit: " << config_.run_data.MAXTIME << "s"
            << std::endl;

  std::cout << "\nProcessing: " << std::flush;
  constexpr std::array<char, 4> kSpinner = {'|', '/', '-', '\\'};

  for (int run = 0; run < config_.run_data.MAXRUNS; ++run) {
    std::cout << "\rProcessing: " << kSpinner[run % kSpinner.size()] << " ["
              << (run + 1) << "]" << std::flush;
    executeRun(run);
  }
  std::cout << "\rProcessing: Pronto!       \n" << std::endl;

  computeFinalStatistics();
  displayResults();

  std::vector<std::string> active_algorithms;
  active_algorithms.reserve(num_active_methods_);
  for (int i = 0; i < num_active_methods_; ++i) {
    active_algorithms.emplace_back(getActiveName(i));
  }

  const int dimension = getProblemDimension();
  auto &ctx = core::SolverContext::instance();

  if (config_.run_data.debug == 0) {
    utils::WriteSolution(active_algorithms, state_.best_solution_global,
                         state_.best_time, state_.total_time,
                         config_.instance_path, dimension);
    utils::WritePoolSolutions(active_algorithms, ctx.getPool(),
                              config_.instance_path, dimension);

    const utils::RunResultSummary summary{
        .algorithms = active_algorithms,
        .best_ofv = state_.best_objective,
        .real_objs = state_.best_solution_global.objs,
        .avg_ofv = state_.average_objective,
        .all_ofvs = state_.objective_values,
        .best_time = state_.best_time,
        .total_time = state_.total_time,
        .instance = config_.instance_path,
        .out_dir = "results",
    };

    if (problem_instance_->getNumObjectives() > 1) {
      utils::WriteMultiObjectiveResults(summary);
    } else {
      utils::WriteResults(summary);
    }
  } else {
    utils::WriteSolutionScreen(active_algorithms, state_.best_solution_global,
                               state_.best_time, state_.total_time,
                               config_.instance_path, dimension);
  }

  utils::WriteConvergenceLog(state_.convergence_history, "results");
}

void RkoSolver::validateConfiguration() const {
  if (num_active_methods_ == 0) {
    throw core::ConfigurationException("No optimization method selected.");
  }
  if (config_.instance_path.empty()) {
    throw core::ConfigurationException("Instance path not provided.");
  }
}

// -------------------------------------------------------------------------
// RUN EXECUTION
// -------------------------------------------------------------------------
void RkoSolver::executeRun(int runIndex) {
  auto &ctx = core::SolverContext::instance();

  const unsigned int base_seed =
      (config_.run_data.seed != 0)
          ? (config_.run_data.seed +
             static_cast<unsigned int>(runIndex * 1000003U))
          : (config_.run_data.debug
                 ? static_cast<unsigned int>(1234 + runIndex)
                 : static_cast<unsigned int>(
                       std::chrono::steady_clock::now()
                           .time_since_epoch()
                           .count()));

  if (config_.run_data.debug > 0 || config_.run_data.seed != 0) {
    std::cout << "[Info] Run " << (runIndex + 1) << " | Seed: " << base_seed
              << std::endl;
  }

  const int max_threads = std::max(omp_get_max_threads(), num_active_methods_);
  ctx.setSeed(base_seed, max_threads);

  const int n_obj = problem_instance_->getNumObjectives();
  initReferencePoints(n_obj);

  core::TSol best_solution_run;
  best_solution_run.ofv = std::numeric_limits<double>::infinity();

  const double start_time = omp_get_wtime();
  ctx.setRunStartTime(core::get_time_in_seconds());

  ctx.clearCycleBudget();
  ctx.resetStopFlag();

  ctx.initializePool(config_.run_data.sizePool);
  core::CreatePoolSolutions(*this, config_.run_data.sizePool);

  syncReferencePointsAndPool(nullptr);

  best_solution_run = ctx.getBestSolution();

  executeParallelMethods(start_time, best_solution_run, base_seed);

  const double end_time = omp_get_wtime();
  updateStatistics(best_solution_run, start_time, end_time);
}

// -------------------------------------------------------------------------
// EXECUÇÃO PARALELA
// -------------------------------------------------------------------------
void RkoSolver::executeParallelMethods(double startTime,
                                       core::TSol &bestSolutionRun,
                                       unsigned int /*baseSeed*/) {
  auto &ctx = core::SolverContext::instance();
  omp_set_num_threads(num_active_methods_);

#pragma omp parallel
  {
    while ((omp_get_wtime() - startTime) < config_.run_data.MAXTIME) {

#pragma omp single
      {
        const double now_wtime = omp_get_wtime();
        const double elapsed = now_wtime - startTime;
        const double remaining = std::max(
            0.0, static_cast<double>(config_.run_data.MAXTIME) - elapsed);
        const double nominal_cycle =
            static_cast<double>(config_.run_data.MAXTIME) *
            static_cast<double>(config_.run_data.restart);
        const double tc = std::min(nominal_cycle, remaining);
        ctx.setCycleBudget(core::get_time_in_seconds(), tc);
        ctx.resetStopFlag();
      }
#pragma omp barrier

      if (const int tid = omp_get_thread_num(); tid < num_active_methods_) {
        try {
          getActiveFunction(tid)(config_.run_data, *this);
        } catch (const core::RkoSolverException &e) {
#pragma omp critical
          std::cerr << "[T-" << tid << "] RKO Exception: " << e.what()
                    << std::endl;
        } catch (const std::runtime_error &e) {
#pragma omp critical
          std::cerr << "[T-" << tid << "] Runtime Exception: " << e.what()
                    << std::endl;
        } catch (const std::logic_error &e) {
#pragma omp critical
          std::cerr << "[T-" << tid << "] Logic Exception: " << e.what()
                    << std::endl;
        } catch (const std::bad_alloc &e) {
#pragma omp critical
          std::cerr << "[T-" << tid << "] Allocation Exception: " << e.what()
                    << std::endl;
        }

        ctx.signalStop();
      }

#pragma omp barrier

#pragma omp single
      {
        syncReferencePointsAndPool(&bestSolutionRun);

        if (const auto ctx_best = ctx.getBestSolution();
            ctx_best.ofv < bestSolutionRun.ofv) {
          bestSolutionRun = ctx_best;

          const double current_time = omp_get_wtime() - startTime;
          state_.convergence_history.emplace_back(current_time, ctx_best.nameMH,
                                                  ctx_best.ofv);
        }

        if ((omp_get_wtime() - startTime) < config_.run_data.MAXTIME) {
          core::CreatePoolSolutions(*this, config_.run_data.sizePool);
          syncReferencePointsAndPool(&bestSolutionRun);
        }
      }
#pragma omp barrier
    }
  }

  ctx.clearCycleBudget();
  ctx.resetStopFlag();
}

// -------------------------------------------------------------------------
// STATISTICS & RESULTS
// -------------------------------------------------------------------------
void RkoSolver::initializeStatistics() {
  state_.best_objective = std::numeric_limits<double>::infinity();
  state_.average_objective = 0.0;
  state_.total_time = 0.0;
  state_.best_time = 0.0;
  state_.best_solution_global.ofv = std::numeric_limits<double>::infinity();
  state_.objective_values.clear();
  state_.objective_values.reserve(config_.run_data.MAXRUNS);
  state_.convergence_history.clear();
}

void RkoSolver::updateStatistics(const core::TSol &runSolution,
                                 double startTime, double endTime) {
  const double run_time = endTime - startTime;

  core::TSol valid_run_sol = runSolution;
  if (problem_instance_->getNumObjectives() > 1 && scalarizer_) {
    std::vector<double> weights = config_.default_weights;
    if (weights.empty() && !valid_run_sol.objs.empty()) {
      weights.assign(valid_run_sol.objs.size(),
                     1.0 / static_cast<double>(valid_run_sol.objs.size()));
    }

    for (size_t k = 0; k < valid_run_sol.objs.size(); ++k) {
      if (!config_.fixed_ideal_point &&
          valid_run_sol.objs[k] < state_.ideal_point[k]) {
        state_.ideal_point[k] = valid_run_sol.objs[k];
      }
    }

    valid_run_sol.ofv = scalarizer_->scalarize(
        valid_run_sol, weights, state_.ideal_point, state_.nadir_point);

    if (!state_.best_solution_global.objs.empty()) {
      state_.best_solution_global.ofv = scalarizer_->scalarize(
          state_.best_solution_global, weights, state_.ideal_point,
          state_.nadir_point);
      state_.best_objective = state_.best_solution_global.ofv;
    }
  }

  if (valid_run_sol.ofv < state_.best_solution_global.ofv) {
    state_.best_solution_global = valid_run_sol;
    state_.best_objective = valid_run_sol.ofv;
    state_.best_time =
        (valid_run_sol.best_time > 0.0) ? valid_run_sol.best_time : run_time;
  }

  state_.average_objective += valid_run_sol.ofv;
  state_.objective_values.emplace_back(valid_run_sol.ofv);
  state_.total_time += run_time;
}

void RkoSolver::computeFinalStatistics() {
  if (config_.run_data.MAXRUNS > 0) {
    state_.average_objective /= config_.run_data.MAXRUNS;
    state_.total_time /= config_.run_data.MAXRUNS;
  }
}

void RkoSolver::displayResults() const {
  std::cout << "\n\n╔════════════════════════════════════════════════════════╗\n"
            << "║                    RESULTS SUMMARY                     ║\n"
            << "╚════════════════════════════════════════════════════════╝\n";
  std::cout << std::fixed << std::setprecision(5);

  if (problem_instance_->getNumObjectives() <= 1) {
    std::cout << "Best Objective:    " << std::abs(state_.best_objective)
              << "\n"
              << "Average Objective: " << std::abs(state_.average_objective)
              << "\n"
              << "Avg Run Time:      " << state_.total_time << "s\n";
  } else {
    std::cout << "Scalarized Fitness (Dist): " << state_.best_objective
              << " (Minimization)\n";
    std::cout << "Real Objectives Values:    [ ";
    for (double val : state_.best_solution_global.objs) {
      std::cout << val << " ";
    }
    std::cout << "]\nAvg Run Time:              " << state_.total_time << "s\n";
    std::cout << "Ideal Point Found:         [ ";
    for (double v : state_.ideal_point) {
      std::cout << v << " ";
    }
    std::cout << "]\n";
  }

  const auto &ctx = core::SolverContext::instance();
  utils::PrintPoolSolutions(ctx.getPool(), getProblemDimension());
}

void RkoSolver::cleanup() const {}

// -------------------------------------------------------------------------
// EVALUATION CORE
// -------------------------------------------------------------------------
void RkoSolver::decodeSolution(core::TSol &sol,
                               const std::vector<double> &lambda) {
  problem_instance_->decode(sol);

  if (problem_instance_->getNumObjectives() <= 1) {
    if (!sol.objs.empty()) {
      sol.ofv = sol.objs[0];
    }
    return;
  }

  std::vector<double> active_lambda = lambda;
  if (active_lambda.empty()) {
    if (!config_.default_weights.empty()) {
      active_lambda = config_.default_weights;
    } else {
      active_lambda.assign(sol.objs.size(),
                           1.0 / static_cast<double>(sol.objs.size()));
    }
  }

#pragma omp critical(scalarization_lock)
  {
    const size_t m = sol.objs.size();
    if (m > state_.ideal_point.size()) {
      state_.ideal_point.resize(m, 1.0e15);
      state_.cand_ideal_point.resize(m, 1.0e15);
      state_.nadir_point.resize(m, -1.0e15);
    }

    for (size_t k = 0; k < m; ++k) {
      if (!config_.fixed_ideal_point && sol.objs[k] < state_.cand_ideal_point[k]) {
        state_.cand_ideal_point[k] = sol.objs[k];
        if (!state_.bounds_initialized && sol.objs[k] < state_.ideal_point[k]) {
          state_.ideal_point[k] = sol.objs[k];
        }
      }

      if (!config_.fixed_nadir_point && !state_.bounds_initialized &&
          sol.objs[k] < 1.0e12 && sol.objs[k] > state_.nadir_point[k]) {
        state_.nadir_point[k] = sol.objs[k];
      }

      if (state_.nadir_point[k] <= state_.ideal_point[k] + 1e-7) {
        state_.nadir_point[k] =
            state_.ideal_point[k] +
            std::max(1.0, std::abs(state_.ideal_point[k]) * 0.1);
      }
    }

    sol.ofv = scalarizer_->scalarize(sol, active_lambda, state_.ideal_point,
                                     state_.nadir_point);
  }
}

int RkoSolver::getProblemDimension() const {
  return problem_instance_->getDimension();
}

int RkoSolver::getNumObjectives() const {
  return problem_instance_->getNumObjectives();
}

void RkoSolver::initReferencePoints(int nObj) {
  if (nObj <= 1) {
    return;
  }

  state_.cand_ideal_point.assign(nObj, 1.0e15);
  state_.bounds_initialized = false;

  if (!config_.user_ideal_point.empty() &&
      static_cast<int>(config_.user_ideal_point.size()) == nObj) {
    state_.ideal_point = config_.user_ideal_point;
    state_.cand_ideal_point = config_.user_ideal_point;
  } else {
    state_.ideal_point.assign(nObj, 1.0e15);
  }

  if (!config_.user_nadir_point.empty() &&
      static_cast<int>(config_.user_nadir_point.size()) == nObj) {
    state_.nadir_point = config_.user_nadir_point;
    state_.bounds_initialized = true;
  } else {
    state_.nadir_point.assign(nObj, -1.0e15);
  }
}

void RkoSolver::syncReferencePointsAndPool(core::TSol *bestRunSol) {
  const int n_obj = problem_instance_->getNumObjectives();
  if (n_obj <= 1 || !scalarizer_) {
    return;
  }

  auto &ctx = core::SolverContext::instance();
  auto &pool = ctx.getPool();

  bool bounds_changed = false;

  if (!config_.fixed_ideal_point) {
    for (int k = 0; k < n_obj; ++k) {
      if (state_.cand_ideal_point[k] < state_.ideal_point[k] - 1e-7) {
        state_.ideal_point[k] = state_.cand_ideal_point[k];
        bounds_changed = true;
      }
    }
  }

  if (!config_.fixed_nadir_point &&
      UpdateNadirFromElitePool(pool, n_obj, state_.ideal_point,
                               state_.nadir_point, state_.bounds_initialized)) {
    bounds_changed = true;
  }

  if (!bounds_changed) {
    return;
  }

  std::vector<double> weights = config_.default_weights;
  if (weights.empty()) {
    weights.assign(n_obj, 1.0 / static_cast<double>(n_obj));
  }

  ctx.rescalarizePool(*scalarizer_, weights, state_.ideal_point,
                      state_.nadir_point);

  if (bestRunSol != nullptr && !bestRunSol->objs.empty()) {
    bestRunSol->ofv = scalarizer_->scalarize(*bestRunSol, weights,
                                             state_.ideal_point,
                                             state_.nadir_point);
  }
}

// -------------------------------------------------------------------------
// HELPER ACCESSORS
// -------------------------------------------------------------------------
std::string RkoSolver::getActiveName(int index) const {
  if (index < 0 || index >= num_active_methods_) {
    return "Unknown";
  }
  const int registry_index = activate_methods_[index];
  return algorithm_registry_[registry_index].name;
}

std::function<void(const core::TRunData &, RkoSolver &)>
RkoSolver::getActiveFunction(int index) const {
  const int registry_index = activate_methods_[index];
  return algorithm_registry_[registry_index].function;
}

} // namespace rkolib
