#include "kimera_rpgo/rpgo.h"

#include <fstream>
#include <iostream>
#include <nlohmann/json.hpp>

#include "kimera_rpgo/pcm/pcm.h"
#include "kimera_rpgo/solver/gnc_solver.h"
#include "kimera_rpgo/solver/gradient_solver.h"
#include "kimera_rpgo/solver/least_squares_solver.h"
#include "kimera_rpgo/utils/g2o.h"
#include "kimera_rpgo/utils/utils.h"
using json = nlohmann::json;

namespace kimera_rpgo {

struct Rpgo::Impl {
  std::unique_ptr<Solver> solver_;
  std::unique_ptr<Pcm> pcm_;

  std::set<size_t> inlier_factors_;

  std::set<size_t> corrupted_odom_factors_;

  gtsam::Values initial_;
  gtsam::NonlinearFactorGraph factors_;

  gtsam::Values result_;
  std::vector<double> inlier_weights_;

  RpgoConfig config_;
  RpgoLog log_;
};

std::ostream& operator<<(std::ostream& os, const RpgoConfig::SolverType& type) {
  switch (type) {
    case RpgoConfig::SolverType::LEAST_SQUARES:
      os << "Least-Squares";
      break;
    case RpgoConfig::SolverType::GRADIENT:
      os << "Gradient-Descent";
      break;
  }

  return os;
}

std::ostream& operator<<(std::ostream& os, const RpgoConfig& config) {
  os << "===== RPGO Config =====\n";
  switch (config.solver_type) {
    case RpgoConfig::SolverType::LEAST_SQUARES:
      os << "solver_type: LEAST-SQUARES\n";
      os << "least_squares_option: " << config.solver_config.least_squares_option
         << "\n";
      break;
    case RpgoConfig::SolverType::GRADIENT:
      os << "solver_type: GRADIENT\n";
      os << "gradient_option: " << config.solver_config.gradient_option << "\n";
      break;
  }

  os << config.solver_config << "\n";
  os << "Use PCM: " << config.use_pcm << "\n";
  if (config.use_pcm) {
    os << config.pcm_config << "\n";
  }

  os << "Use GNC: " << config.solver_config.use_gnc << "\n";
  if (config.solver_config.use_gnc) {
    os << config.solver_config.gnc_params << "\n";
  }

  os << "loss_type: " << config.loss_type << "\n";
  os << "loss_threshold_c: " << config.loss_threshold_c << "\n";
  return os;
}

Rpgo::Rpgo(const RpgoConfig& config, bool print_config)
    : impl_(std::make_unique<Impl>()) {
  impl_->config_ = config;
  if (print_config) {
    std::cout << impl_->config_;
  }

  switch (impl_->config_.solver_type) {
    case RpgoConfig::SolverType::LEAST_SQUARES:
      if (impl_->config_.solver_config.use_gnc) {
        impl_->solver_ = std::make_unique<GncSolver>(impl_->config_.solver_config);
      } else {
        impl_->solver_ =
            std::make_unique<LeastSquaresSolver>(impl_->config_.solver_config);
      }

      break;
    case RpgoConfig::SolverType::GRADIENT:
      if (impl_->config_.solver_config.use_gnc) {
        throw std::invalid_argument("Cannot run GNC with gradient descent");
      }

      impl_->solver_ = std::make_unique<GradientSolver>(impl_->config_.solver_config);
      break;
    default:
      throw std::invalid_argument("Unexpected Solver type");
      break;
  }

  if (impl_->config_.use_pcm) {
    impl_->pcm_ = std::make_unique<Pcm>(impl_->config_.pcm_config);
  }
}

Rpgo::~Rpgo() = default;

void Rpgo::clear() {
  impl_->corrupted_odom_factors_.clear();
  impl_->initial_ = gtsam::Values();
  impl_->factors_ = gtsam::NonlinearFactorGraph();
  impl_->result_ = gtsam::Values();
  impl_->inlier_weights_.clear();

  impl_->solver_->clear();
  impl_->log_ = RpgoLog();
}

void Rpgo::loadG2o(const std::string& g2o, bool is_3d) {
  // Load g2o
  const auto& graph_values = gtsam::readG2owithLmks(
      g2o, is_3d, impl_->config_.loss_type, impl_->config_.loss_threshold_c);
  impl_->factors_ = *graph_values.first;
  impl_->initial_ = *graph_values.second;
}

void Rpgo::addFactors(const gtsam::NonlinearFactorGraph& factors) {
  impl_->factors_.add(factors);
}

void Rpgo::addValues(const gtsam::Values& values) {
  for (const auto& key_value : values) {
    if (impl_->initial_.exists(key_value.key)) {
      continue;
    }

    impl_->initial_.insert(key_value.key, key_value.value);

    // TODO(Yun): interpolate then add?
    impl_->result_.insert(key_value.key, key_value.value);
  }
}

void Rpgo::fixFirstPose(bool is_3d) {
  auto first_key = impl_->initial_.keys().front();
  if (is_3d) {
    impl_->factors_.add(gtsam::PriorFactor<gtsam::Pose3>(
        first_key,
        impl_->initial_.at<gtsam::Pose3>(first_key),
        gtsam::noiseModel::Isotropic::Precision(6, 1.0e+4)));
  } else {
    impl_->factors_.add(gtsam::PriorFactor<gtsam::Pose2>(
        first_key,
        impl_->initial_.at<gtsam::Pose2>(first_key),
        gtsam::noiseModel::Isotropic::Precision(3, 1.0e+4)));
  }
}

void Rpgo::setKnownInliers(std::set<size_t> inliers) {
  impl_->inlier_factors_ = inliers;
}

void Rpgo::setCorruptedOdom(size_t index) {
  impl_->corrupted_odom_factors_.insert(index);
}

void Rpgo::run() {
  // Call solver to optimize and update result
  impl_->log_.num_variables = impl_->initial_.size();
  impl_->log_.num_factors = impl_->factors_.size();

  gtsam::NonlinearFactorGraph consistent_factors = impl_->factors_;

  auto start = std::chrono::system_clock::now();
  if (impl_->config_.use_pcm) {
    impl_->pcm_->processBatch(impl_->factors_, impl_->corrupted_odom_factors_);
    consistent_factors = impl_->pcm_->getInlierGraph();
    // TODO(Yun) hacky. Cleaner way to "initialize" after PCM?
    auto temp_solver = LeastSquaresSolver(impl_->config_.solver_config);
    std::vector<double> temp_weights;
    impl_->initial_ =
        temp_solver.solve(consistent_factors, impl_->initial_, temp_weights);
  }

  std::vector<double> solver_inlier_weights;
  impl_->solver_->setCorruptedOdom(impl_->corrupted_odom_factors_);
  impl_->solver_->setKnownInliers(impl_->inlier_factors_);
  impl_->result_ =
      impl_->solver_->solve(consistent_factors, impl_->initial_, solver_inlier_weights);

  // Construct proper weights (accounting for PCM)
  if (impl_->config_.use_pcm) {
    auto pcm_inliers = impl_->pcm_->getInlierIndices();
    impl_->inlier_weights_ = std::vector<double>(impl_->factors_.size(), 0);
    for (size_t i = 0; i < pcm_inliers.size(); i++) {
      auto idx = pcm_inliers[i];
      impl_->inlier_weights_[idx] = solver_inlier_weights[i];
    }
  } else {
    impl_->inlier_weights_ = solver_inlier_weights;
  }

  auto end = std::chrono::system_clock::now();
  impl_->log_.elapsed =
      std::chrono::duration_cast<std::chrono::milliseconds>(end - start);
  if (impl_->config_.print_summary) {
    size_t num_inliers = 0;
    for (const auto& inlier : impl_->inlier_weights_) {
      if (inlier > 0.5) {
        num_inliers++;
      }
    }

    std::cout << "Optimized in " << impl_->log_.elapsed.count() << "(ms). "
              << impl_->factors_.size() << " total factors with " << num_inliers
              << " inliers\n";
  }
}

void Rpgo::writeResult(const std::string& output_g2o) const {
  // Save result to g2o
  saveG2o(impl_->factors_, impl_->result_, output_g2o);
}

void Rpgo::writeLog(const std::string& output_json) const {
  const auto& solver_log = impl_->solver_->getLog();
  json log;

  log["#variables"] = impl_->log_.num_variables;
  log["#factors"] = impl_->log_.num_factors;
  log["elapsed_ms"] = impl_->log_.elapsed.count();
  log["#solver_ariables"] = solver_log.num_variables;
  log["#solver_factors"] = solver_log.num_factors;
  log["solver_elapsed_ms"] = solver_log.elapsed.count();

  std::ofstream file(output_json);
  file << log;
}

const gtsam::Values& Rpgo::getResult() const { return impl_->result_; }

const gtsam::NonlinearFactorGraph& Rpgo::getFactors() const { return impl_->factors_; }

const std::vector<double>& Rpgo::getInlierWeights() const {
  return impl_->inlier_weights_;
}

const SolverLog& Rpgo::getSolverLog() const { return impl_->solver_->getLog(); }

const RpgoLog& Rpgo::getLog() const { return impl_->log_; }

void Rpgo::setIterationCallback(const IterationCallback& callback) {
  impl_->solver_->setIterationCallback(callback);
}

}  // namespace kimera_rpgo
