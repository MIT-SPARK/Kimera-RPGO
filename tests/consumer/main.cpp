#include <gtsam/geometry/Pose2.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/slam/PriorFactor.h>

#include <cmath>

#include "kimera_rpgo/rpgo.h"

int main() {
  kimera_rpgo::RpgoConfig config;
  config.print_summary = false;
  kimera_rpgo::Rpgo optimizer(config, false);
  gtsam::Values initial;
  initial.insert(0, gtsam::Pose2(5, 0, 0));
  gtsam::NonlinearFactorGraph factors;
  factors.emplace_shared<gtsam::PriorFactor<gtsam::Pose2>>(
      0, gtsam::Pose2(), gtsam::noiseModel::Isotropic::Sigma(3, 1));
  optimizer.addValues(initial);
  optimizer.addFactors(factors);
  optimizer.run();
  return std::abs(optimizer.getResult().at<gtsam::Pose2>(0).x()) < 1e-4 ? 0 : 1;
}
