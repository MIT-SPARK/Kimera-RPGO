#include "kimera_rpgo/solver/solver.h"

#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>

#include <iostream>

namespace kimera_rpgo {
using gtsam::NonlinearFactorGraph;
using gtsam::Values;

void SolverLog::print() const {
  std::cout << "===== Solver Log =====\n";
  std::cout << "# vars: " << num_variables << "\n";
  std::cout << "# factors: " << num_factors << "\n";
  std::cout << "Elapsed (ms): " << elapsed.count() << "\n";
}

Solver::Solver(const SolverConfig& config) : config_(config) {}

Solver::~Solver() = default;

void Solver::clear() {
  corrupted_odom_indices_.clear();
  known_inliers_.clear();
  log_ = {};
}

gtsam::Values Solver::solve(const NonlinearFactorGraph& factors,
                            const Values& initial,
                            std::vector<double>& weights) {
  log_ = {};
  auto start = std::chrono::steady_clock::now();

  // Figure out better way to handle logging iteration errors
  const auto results = optimize(factors, initial, weights);
  auto end = std::chrono::steady_clock::now();
  log_.num_variables = initial.size();
  log_.num_factors = factors.size();
  log_.elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(end - start);
  return results;
}

}  // namespace kimera_rpgo
