#include <gtest/gtest.h>
#include <gtsam/geometry/Pose2.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/slam/PriorFactor.h>

#include <filesystem>

#include "kimera_rpgo/pose_graph_4dof.h"
#include "kimera_rpgo/rpgo.h"
#include "test_config.h"

namespace kimera_rpgo {
namespace {

TEST(Rpgo, InitialValuesAreNotOptimizationResults) {
  Rpgo optimizer(RpgoConfig{}, false);
  gtsam::Values initial;
  initial.insert(0, gtsam::Pose2(5, 0, 0));
  optimizer.addValues(initial);
  EXPECT_TRUE(optimizer.getResult().empty());
}

TEST(Rpgo, LoadingGraphDiscardsKnownInliersFromPreviousInput) {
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

TEST(Rpgo, OptimizesNative4DoFGraph) {
  const gtsam::Pose4DoF first(1.0, 2.0, 3.0, 0.7, 0.2, -0.3);
  const gtsam::Pose4DoF second(2.0, -1.0, 0.5, -0.4, -0.1, 0.4);
  const auto noise = gtsam::noiseModel::Isotropic::Variance(4, 0.01);
  gtsam::NonlinearFactorGraph factors;
  factors.emplace_shared<gtsam::PriorFactor<gtsam::Pose4DoF>>(0, first, noise);
  factors.emplace_shared<Pose4BetweenFactor>(0, 1, first.between(second), noise);
  gtsam::Values initial;
  initial.insert(0, first);
  const auto delta = (gtsam::Vector4() << 0.4, -0.2, 0.3, 0.2).finished();
  initial.insert(1, second.retract(delta, {}, {}));
  RpgoConfig config;
  config.print_summary = false;
  Rpgo optimizer(config, false);
  optimizer.addFactors(factors);
  optimizer.addValues(initial);
  optimizer.run();
  ASSERT_EQ(optimizer.getResult().size(), 2u);
  EXPECT_TRUE(optimizer.getResult().at<gtsam::Pose4DoF>(0).equals(first, 1e-6));
  EXPECT_TRUE(optimizer.getResult().at<gtsam::Pose4DoF>(1).equals(second, 1e-6));
}

TEST(Rpgo, RejectsPcmForNative4DoFValues) {
  RpgoConfig config;
  config.print_summary = false;
  config.use_pcm = true;
  Rpgo optimizer(config, false);
  gtsam::Values initial;
  initial.insert(0, gtsam::Pose4DoF());
  optimizer.addValues(initial);
  EXPECT_THROW(optimizer.run(), std::invalid_argument);
}

TEST(Rpgo, Rejects4DoFG2oExportBeforeOpeningFile) {
  RpgoConfig config;
  config.print_summary = false;
  Rpgo optimizer(config, false);
  gtsam::Values initial;
  initial.insert(0, gtsam::Pose4DoF());
  optimizer.addValues(initial);
  gtsam::NonlinearFactorGraph factors;
  factors.emplace_shared<gtsam::PriorFactor<gtsam::Pose4DoF>>(
      0, gtsam::Pose4DoF(), gtsam::noiseModel::Isotropic::Variance(4, 0.01));
  optimizer.addFactors(factors);
  optimizer.run();
  const auto output = std::filesystem::path(testing::TempDir()) / "rpgo_4dof.g2o";
  EXPECT_THROW(optimizer.writeResult(output.string()), std::invalid_argument);
  EXPECT_FALSE(std::filesystem::exists(output));
}

}  // namespace
}  // namespace kimera_rpgo
