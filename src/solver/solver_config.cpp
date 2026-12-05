#include "kimera_rpgo/solver/solver_config.h"

#include <ostream>

namespace kimera_rpgo {

std::ostream& operator<<(std::ostream& os,
                         SolverConfig::LeastSquaresOption option) {
  switch (option) {
    case SolverConfig::LeastSquaresOption::GN:
      os << "Gauss-Newton";
      break;
    case SolverConfig::LeastSquaresOption::LM:
      os << "Levenberg-Marquardt";
      break;
    case SolverConfig::LeastSquaresOption::DOGLEG:
      os << "Dogleg";
      break;
  }

  return os;
}

std::ostream& operator<<(std::ostream& os,
                         SolverConfig::GradientOption option) {
  switch (option) {
    case SolverConfig::GradientOption::GRADIENT:
      os << "Gradient-Descent";
      break;
    case SolverConfig::GradientOption::CONJUGATE:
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
