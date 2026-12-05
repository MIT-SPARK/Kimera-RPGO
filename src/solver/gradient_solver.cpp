#include "kimera_rpgo/solver/gradient_solver.h"

#include <gtsam/nonlinear/NonlinearConjugateGradientOptimizer.h>

#include "gtsam_config.h"
#include "kimera_rpgo/utils/utils.h"

namespace kimera_rpgo {
using gtsam::NoiseModelFactor;
using gtsam::NonlinearConjugateGradientOptimizer;
using gtsam::NonlinearFactorGraph;
using gtsam::Values;

GradientSolver::GradientSolver(const SolverConfig& config) : Solver(config) {}

GradientSolver::~GradientSolver() = default;

gtsam::Values GradientSolver::optimize(const NonlinearFactorGraph& factors,
                                       const Values& initial,
                                       std::vector<double>& weights) {
  const detail::OptimizerContext context{config_.verbosity, iter_callback_};
  const auto params = detail::makeParams(config_.gradient, context);
  switch (config_.gradient_option) {
    case GradientOption::GRADIENT:
      throw std::logic_error("Not yet exposed by GTSAM");

    case GradientOption::CONJUGATE:
      break;
    default:
      throw std::invalid_argument("Unknown gradient descent option");
      break;
  }

  NonlinearConjugateGradientOptimizer gradient_optimizer(factors, initial, params);
  auto result = gradient_optimizer.optimize();
  weights.resize(factors.size());
  for (size_t i = 0; i < factors.size(); i++) {
    // TODO(Yun) handle factors not derived from NoiseModelFactor
    auto factor = factor_pointer_cast<NoiseModelFactor>(factors[i]);
    if (!factor) {
      throw std::runtime_error("factor not derived from NoiseModelFactor!");
    }

    weights[i] = factor->weight(result);
  }

  return result;
}
}  // namespace kimera_rpgo
