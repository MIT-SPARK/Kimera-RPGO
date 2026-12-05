#pragma once

#include <gtsam/nonlinear/DoglegOptimizer.h>
#include <gtsam/nonlinear/GaussNewtonOptimizer.h>
#include <gtsam/nonlinear/LevenbergMarquardtParams.h>

#include <stdexcept>

#include "kimera_rpgo/solver/solver.h"

namespace kimera_rpgo::detail {

struct OptimizerContext {
  int verbosity;
  const Solver::IterationCallback& callback;
};

template <typename Params>
void configure(Params& params,
               const OptimizerConfig& config,
               const OptimizerContext& context) {
  if (context.verbosity < 0 || context.verbosity > 5) {
    throw std::invalid_argument("Optimizer verbosity must be between 0 and 5");
  }

  params.maxIterations = config.max_iterations;
  params.relativeErrorTol = config.relative_error_tol;
  params.absoluteErrorTol = config.absolute_error_tol;
  params.errorTol = config.error_tol;
  params.verbosity =
      static_cast<gtsam::NonlinearOptimizerParams::Verbosity>(context.verbosity);
  params.iterationHook = context.callback;
}

inline gtsam::GaussNewtonParams makeParams(const GaussNewtonConfig& config,
                                           const OptimizerContext& context) {
  config.optimizer.validate();

  gtsam::GaussNewtonParams params;
  configure(params, config.optimizer, context);
  return params;
}

inline gtsam::LevenbergMarquardtParams makeParams(
    const LevenbergMarquardtConfig& config,
    const OptimizerContext& context) {
  config.validate();

  gtsam::LevenbergMarquardtParams params;
  configure(params, config.optimizer, context);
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
                                      const OptimizerContext& context) {
  config.validate();

  gtsam::DoglegParams params;
  configure(params, config.optimizer, context);
  params.deltaInitial = config.delta_initial;
  return params;
}

inline gtsam::NonlinearOptimizerParams makeParams(const GradientConfig& config,
                                                  const OptimizerContext& context) {
  config.optimizer.validate();

  gtsam::NonlinearOptimizerParams params;
  configure(params, config.optimizer, context);
  return params;
}

}  // namespace kimera_rpgo::detail
