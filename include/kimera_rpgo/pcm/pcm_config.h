#pragma once

#include <iosfwd>

namespace kimera_rpgo {

struct PcmConfig {
  bool odom_check = false;

  double trans_threshold = 0.1;
  double rot_threshold = 0.01;
  double mahalanobis_threshold = 1.0;

  double odom_trans_threshold = 0.5;
  double odom_rot_threshold = 0.1;
  double odom_mahalanobis_threshold = 5.0;

  enum class MaxCliqueMode {
    EXACT,
    HEURISTIC,
    INCREMENTAL
  } max_clique_mode = MaxCliqueMode::HEURISTIC;

  enum class MetricType { NODE, COVARIANCE } metric_type = MetricType::NODE;
};

std::ostream& operator<<(std::ostream& os, const PcmConfig::MaxCliqueMode& mode);

std::ostream& operator<<(std::ostream& os, const PcmConfig& type);

}  // namespace kimera_rpgo
