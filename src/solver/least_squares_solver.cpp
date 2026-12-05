#include "kimera_rpgo/solver/least_squares_solver.h"

#include <gtsam/nonlinear/DoglegOptimizer.h>
#include <gtsam/nonlinear/GaussNewtonOptimizer.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>

#include "gtsam_config.h"
#include "kimera_rpgo/utils/utils.h"

namespace kimera_rpgo {

using gtsam::DoglegOptimizer;
using gtsam::GaussNewtonOptimizer;
using gtsam::LevenbergMarquardtOptimizer;
using gtsam::NoiseModelFactor;
using gtsam::NonlinearFactorGraph;
using gtsam::Values;

using gtsam::NonlinearOptimizer;

LeastSquaresSolver::LeastSquaresSolver(const SolverConfig& config)
    : Solver(config) {}

LeastSquaresSolver::~LeastSquaresSolver() = default;

gtsam::Values LeastSquaresSolver::optimize(const NonlinearFactorGraph& graph,
                                           const Values& init,
                                           std::vector<double>& weights) {
  std::unique_ptr<NonlinearOptimizer> optimizer;
  switch (config_.least_squares_option) {
    case SolverConfig::LeastSquaresOption::GN: {
      const auto params = detail::makeParams(
          config_.gauss_newton, config_.verbosity, iter_callback_);
      optimizer = std::make_unique<GaussNewtonOptimizer>(graph, init, params);
      break;
    }

    case SolverConfig::LeastSquaresOption::LM: {
      const auto params = detail::makeParams(
          config_.levenberg_marquardt, config_.verbosity, iter_callback_);
      optimizer =
          std::make_unique<LevenbergMarquardtOptimizer>(graph, init, params);
      break;
    }

    case SolverConfig::LeastSquaresOption::DOGLEG: {
      const auto params =
          detail::makeParams(config_.dogleg, config_.verbosity, iter_callback_);
      optimizer = std::make_unique<DoglegOptimizer>(graph, init, params);
      break;
    }

    default:
      throw std::invalid_argument("Unexpected Least Squares option");
  }

  if (!optimizer) {
    throw std::invalid_argument("Invalid optimizer config!");
  }

  const auto result = optimizer->optimize();

  weights.resize(graph.size());
  for (size_t i = 0; i < graph.size(); i++) {
    // TODO(Yun) handle factors not derived from NoiseModelFactor
    auto factor = factor_pointer_cast<NoiseModelFactor>(graph[i]);
    if (!factor) {
      throw std::runtime_error("factor not derived from NoiseModelFactor!");
    }

    weights[i] = factor->weight(result);
  }

  return result;
}

}  // namespace kimera_rpgo
