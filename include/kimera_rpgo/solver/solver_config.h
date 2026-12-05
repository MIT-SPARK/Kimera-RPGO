#pragma once

#include <cstddef>
#include <iosfwd>

#include "kimera_rpgo/utils/types.h"

namespace kimera_rpgo {

struct OptimizerConfig {
  size_t max_iterations = 100;
  double relative_error_tol = 1e-5;
  double absolute_error_tol = 1e-5;
  double error_tol = 0.0;

  void validate() const;
};

struct GaussNewtonConfig {
  OptimizerConfig optimizer;
};

struct LevenbergMarquardtConfig {
  OptimizerConfig optimizer;
  double lambda_initial = 1e-5;
  double lambda_factor = 10.0;
  double lambda_upper_bound = 1e5;
  double lambda_lower_bound = 0.0;
  double min_model_fidelity = 1e-3;
  bool diagonal_damping = false;
  bool use_fixed_lambda_factor = true;
  double min_diagonal = 1e-6;
  double max_diagonal = 1e32;

  void validate() const;
};

struct DoglegConfig {
  OptimizerConfig optimizer;
  double delta_initial = 1.0;

  void validate() const;
};

struct GradientConfig {
  OptimizerConfig optimizer{1000, 1e-5, 1e-5, 0.0};
};

struct GncParams {
  double barc_sq = 0;
  //! A nonpositive barc_sq selects inlier_probability instead.
  double inlier_probability = 0.7;
  double mu_step = 1.4;
  size_t max_iterations = 100;
  bool fix_odom = true;
  LossType robust_cost = LossType::TLS;
};

struct SolverConfig {
  int verbosity = 0;
  enum class LeastSquaresOption { GN, LM, DOGLEG };
  enum class GradientOption { GRADIENT, CONJUGATE };

  LeastSquaresOption least_squares_option = LeastSquaresOption::LM;
  GradientOption gradient_option = GradientOption::CONJUGATE;
  GaussNewtonConfig gauss_newton;
  LevenbergMarquardtConfig levenberg_marquardt;
  DoglegConfig dogleg;
  GradientConfig gradient;
  bool use_gnc = false;
  GncParams gnc_params;
};

using LeastSquaresOption = SolverConfig::LeastSquaresOption;
using GradientOption = SolverConfig::GradientOption;

std::ostream& operator<<(std::ostream& os, LeastSquaresOption option);
std::ostream& operator<<(std::ostream& os, GradientOption option);
std::ostream& operator<<(std::ostream& os, const OptimizerConfig& config);
std::ostream& operator<<(std::ostream& os, const GncParams& params);
std::ostream& operator<<(std::ostream& os, const SolverConfig& config);

}  // namespace kimera_rpgo
