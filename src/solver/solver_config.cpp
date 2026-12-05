#include "kimera_rpgo/solver/solver_config.h"

#include <cmath>
#include <ostream>
#include <stdexcept>

namespace kimera_rpgo {

void OptimizerConfig::validate() const {
  if (!std::isfinite(relative_error_tol) || relative_error_tol < 0 ||
      !std::isfinite(absolute_error_tol) || absolute_error_tol < 0 ||
      !std::isfinite(error_tol) || error_tol < 0) {
    throw std::invalid_argument("Invalid optimizer tolerances");
  }
}

void LevenbergMarquardtConfig::validate() const {
  optimizer.validate();
  if (!std::isfinite(lambda_initial) || lambda_initial <= 0 ||
      !std::isfinite(lambda_factor) || lambda_factor <= 1 ||
      !std::isfinite(lambda_lower_bound) || lambda_lower_bound < 0 ||
      !std::isfinite(lambda_upper_bound) || lambda_upper_bound < lambda_initial ||
      lambda_lower_bound > lambda_initial || !std::isfinite(min_model_fidelity) ||
      min_model_fidelity < 0 || !std::isfinite(min_diagonal) || min_diagonal <= 0 ||
      !std::isfinite(max_diagonal) || max_diagonal < min_diagonal) {
    throw std::invalid_argument("Invalid Levenberg-Marquardt configuration");
  }
}

void DoglegConfig::validate() const {
  optimizer.validate();
  if (!std::isfinite(delta_initial) || delta_initial <= 0) {
    throw std::invalid_argument("Dogleg radius must be positive");
  }
}

std::ostream& operator<<(std::ostream& os, LeastSquaresOption option) {
  switch (option) {
    case LeastSquaresOption::GN:
      os << "Gauss-Newton";
      break;
    case LeastSquaresOption::LM:
      os << "Levenberg-Marquardt";
      break;
    case LeastSquaresOption::DOGLEG:
      os << "Dogleg";
      break;
  }

  return os;
}

std::ostream& operator<<(std::ostream& os, GradientOption option) {
  switch (option) {
    case GradientOption::GRADIENT:
      os << "Gradient-Descent";
      break;
    case GradientOption::CONJUGATE:
      os << "Conjugate-Gradient-Descent";
      break;
  }

  return os;
}

std::ostream& operator<<(std::ostream& os, const OptimizerConfig& params) {
  os << "OptimizerConfig:\n";
  os << "  max_iterations: " << params.max_iterations << "\n";
  os << "  relative_error_tol: " << params.relative_error_tol << "\n";
  os << "  absolute_error_tol: " << params.absolute_error_tol << "\n";
  os << "  error_tol: " << params.error_tol << "\n";
  return os;
}

std::ostream& operator<<(std::ostream& os, const GncParams& params) {
  os << "GncParams:\n";
  if (params.barc_sq > 0) {
    os << "  barc_sq: " << params.barc_sq << "\n";
  } else {
    os << "  inlier_probability: " << params.inlier_probability << "\n";
  }

  os << "  max_iterations: " << params.max_iterations << "\n";
  os << "  mu_step: " << params.mu_step << "\n";
  os << "  robust_cost: " << params.robust_cost << "\n";
  return os;
}

std::ostream& operator<<(std::ostream& os, const SolverConfig& config) {
  os << "least_squares_option: " << config.least_squares_option << "\n";
  os << "gradient_option: " << config.gradient_option << "\n";
  os << "gauss_newton: \n" << config.gauss_newton.optimizer;
  os << "levenberg_marquardt: \n" << config.levenberg_marquardt.optimizer;
  os << "dogleg: \n" << config.dogleg.optimizer;
  os << "gradient: \n" << config.gradient.optimizer;
  os << "use_gnc: " << config.use_gnc << "\n";
  os << "gnc_params: \n" << config.gnc_params << "\n";
  return os;
}
}  // namespace kimera_rpgo
