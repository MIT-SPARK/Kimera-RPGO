#pragma once

#include <gtsam/nonlinear/DoglegOptimizer.h>
#include <gtsam/nonlinear/GaussNewtonOptimizer.h>
#include <gtsam/nonlinear/LevenbergMarquardtParams.h>

#include <cmath>
#include <stdexcept>

#include "kimera_rpgo/solver/solver.h"

namespace kimera_rpgo::detail {

template <typename Params>
void configure(Params& params,
               const OptimizerConfig& config,
               int verbosity,
               const Solver::IterationCallback& callback) {
  if (!std::isfinite(config.relative_error_tol) || config.relative_error_tol < 0 ||
      !std::isfinite(config.absolute_error_tol) || config.absolute_error_tol < 0 ||
      !std::isfinite(config.error_tol) || config.error_tol < 0 || verbosity < 0 ||
      verbosity > 5) {
    throw std::invalid_argument("Invalid optimizer tolerances or verbosity");
  }

  params.maxIterations = config.max_iterations;
  params.relativeErrorTol = config.relative_error_tol;
  params.absoluteErrorTol = config.absolute_error_tol;
  params.errorTol = config.error_tol;
  params.verbosity = static_cast<gtsam::NonlinearOptimizerParams::Verbosity>(verbosity);
  params.iterationHook = callback;
}

inline gtsam::GaussNewtonParams makeParams(const GaussNewtonConfig& config,
                                           int verbosity,
                                           const Solver::IterationCallback& callback) {
  gtsam::GaussNewtonParams params;
  configure(params, config.optimizer, verbosity, callback);
  return params;
}

inline gtsam::LevenbergMarquardtParams makeParams(
    const LevenbergMarquardtConfig& config,
    int verbosity,
    const Solver::IterationCallback& callback) {
  if (!std::isfinite(config.lambda_initial) || config.lambda_initial <= 0 ||
      !std::isfinite(config.lambda_factor) || config.lambda_factor <= 1 ||
      !std::isfinite(config.lambda_lower_bound) || config.lambda_lower_bound < 0 ||
      !std::isfinite(config.lambda_upper_bound) ||
      config.lambda_upper_bound < config.lambda_initial ||
      config.lambda_lower_bound > config.lambda_initial ||
      !std::isfinite(config.min_model_fidelity) || config.min_model_fidelity < 0 ||
      !std::isfinite(config.min_diagonal) || config.min_diagonal <= 0 ||
      !std::isfinite(config.max_diagonal) ||
      config.max_diagonal < config.min_diagonal) {
    throw std::invalid_argument("Invalid Levenberg-Marquardt configuration");
  }

  gtsam::LevenbergMarquardtParams params;
  configure(params, config.optimizer, verbosity, callback);
  params.lambdaInitial = config.lambda_initial;
  params.lambdaFactor = config.lambda_factor;
  params.lambdaUpperBound = config.lambda_upper_bound;
  params.lambdaLowerBound = config.lambda_lower_bound;
  params.minModelFidelity = config.min_model_fidelity;
  params.diagonalDamping = config.diagonal_damping;
  params.useFixedLambdaFactor = config.use_fixed_lambda_factor;
  params.minDiagonal = config.min_diagonal;
  params.maxDiagonal = config.max_diagonal;
  return params;
}

inline gtsam::DoglegParams makeParams(const DoglegConfig& config,
                                      int verbosity,
                                      const Solver::IterationCallback& callback) {
  if (!std::isfinite(config.delta_initial) || config.delta_initial <= 0) {
    throw std::invalid_argument("Dogleg radius must be positive");
  }

  gtsam::DoglegParams params;
  configure(params, config.optimizer, verbosity, callback);
  params.deltaInitial = config.delta_initial;
  return params;
}

inline gtsam::NonlinearOptimizerParams makeParams(
    const GradientConfig& config,
    int verbosity,
    const Solver::IterationCallback& callback) {
  gtsam::NonlinearOptimizerParams params;
  configure(params, config.optimizer, verbosity, callback);
  return params;
}

}  // namespace kimera_rpgo::detail
