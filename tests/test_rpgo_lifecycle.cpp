#include <gtest/gtest.h>
#include <gtsam/geometry/Pose2.h>
#include <gtsam/nonlinear/Values.h>

#include "kimera_rpgo/rpgo.h"
#include "test_config.h"

namespace kimera_rpgo {
namespace {

TEST(RpgoLifecycle, InitialValuesAreNotOptimizationResults) {
  Rpgo optimizer(RpgoConfig{}, false);
  gtsam::Values initial;
  initial.insert(0, gtsam::Pose2(5, 0, 0));
  optimizer.addValues(initial);
  EXPECT_TRUE(optimizer.getResult().empty());
}

TEST(RpgoLifecycle, LoadingGraphDiscardsKnownInliersFromPreviousInput) {
  RpgoConfig config;
  config.print_summary = false;
  config.solver_config.use_gnc = true;
  Rpgo optimizer(config, false);
  const auto path = std::string(DATASET_PATH) + "/test_2d_robust.g2o";
  optimizer.loadG2o(path, false);
  optimizer.fixFirstPose(false);
  optimizer.setKnownInliers({9});
  optimizer.run();
  ASSERT_EQ(optimizer.getInlierWeights().size(), 13);
  EXPECT_DOUBLE_EQ(optimizer.getInlierWeights()[9], 1);

  optimizer.loadG2o(path, false);
  optimizer.fixFirstPose(false);
  optimizer.run();
  ASSERT_EQ(optimizer.getInlierWeights().size(), 13);
  EXPECT_DOUBLE_EQ(optimizer.getInlierWeights()[9], 0);
  EXPECT_NEAR(optimizer.getResult().at<gtsam::Pose2>(9).x(), 9, 1e-3);
}

}  // namespace
}  // namespace kimera_rpgo
