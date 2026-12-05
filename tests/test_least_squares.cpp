#include <CppUnitLite/TestHarness.h>
#include <gtsam/geometry/Pose2.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>

#include <memory>
#include <random>
#include <string>
#include <vector>

#include "gtest/gtest.h"
#include "kimera_rpgo/rpgo.h"
#include "test_config.h"

using namespace kimera_rpgo;

/* ************************************************************************* */
TEST(RpgoLeastSquares2D, GaussNewton) {
  RpgoConfig config;
  config.solver_type = RpgoConfig::SolverType::LEAST_SQUARES;
  config.solver_config.least_squares_option = LeastSquaresOption::GN;

  Rpgo test(config);

  // load graph
  std::string g2o_file = std::string(DATASET_PATH) + "/test_2d.g2o";
  test.loadG2o(g2o_file, false);
  test.fixFirstPose(false);
  test.run();

  const auto& result = test.getResult();

  EXPECT_EQ(result.size(), size_t(10));
  EXPECT_TRUE(gtsam::assert_equal(gtsam::Pose2(), result.at<gtsam::Pose2>(0)));
  EXPECT_TRUE(
      gtsam::assert_equal(gtsam::Pose2(gtsam::Rot2(0.1), gtsam::Point2(9, 0.09)),
                          result.at<gtsam::Pose2>(9),
                          1.0e-03));
}

/* ************************************************************************* */
TEST(RpgoLeastSquares2D, LevenbergMarquardt) {
  RpgoConfig config;
  config.solver_type = RpgoConfig::SolverType::LEAST_SQUARES;
  config.solver_config.least_squares_option = LeastSquaresOption::LM;

  Rpgo test(config);

  // load graph
  std::string g2o_file = std::string(DATASET_PATH) + "/test_2d.g2o";
  test.loadG2o(g2o_file, false);
  test.fixFirstPose(false);
  test.run();

  const auto& result = test.getResult();

  EXPECT_EQ(result.size(), size_t(10));
  EXPECT_TRUE(gtsam::assert_equal(gtsam::Pose2(), result.at<gtsam::Pose2>(0)));
  EXPECT_TRUE(
      gtsam::assert_equal(gtsam::Pose2(gtsam::Rot2(0.1), gtsam::Point2(9, 0.09)),
                          result.at<gtsam::Pose2>(9),
                          1.0e-05));
}

/* ************************************************************************* */
TEST(RpgoLeastSquares2D, Dogleg) {
  RpgoConfig config;
  config.solver_type = RpgoConfig::SolverType::LEAST_SQUARES;
  config.solver_config.least_squares_option = LeastSquaresOption::DOGLEG;

  Rpgo test(config);

  // load graph
  std::string g2o_file = std::string(DATASET_PATH) + "/test_2d.g2o";
  test.loadG2o(g2o_file, false);
  test.fixFirstPose(false);
  test.run();

  const auto& result = test.getResult();

  EXPECT_EQ(result.size(), size_t(10));
  EXPECT_TRUE(gtsam::assert_equal(gtsam::Pose2(), result.at<gtsam::Pose2>(0)));
  EXPECT_TRUE(
      gtsam::assert_equal(gtsam::Pose2(gtsam::Rot2(0.1), gtsam::Point2(9, 0.09)),
                          result.at<gtsam::Pose2>(9),
                          1.0e-05));
}

/* ************************************************************************* */
TEST(RpgoLeastSquares3D, GaussNewton) {
  RpgoConfig config;
  config.solver_type = RpgoConfig::SolverType::LEAST_SQUARES;
  config.solver_config.least_squares_option = LeastSquaresOption::GN;

  Rpgo test(config);

  // load graph
  std::string g2o_file = std::string(DATASET_PATH) + "/test_3d.g2o";
  test.loadG2o(g2o_file, true);
  test.fixFirstPose(true);
  test.run();

  const auto& result = test.getResult();

  gtsam::Key key0 = gtsam::Symbol('d', 0);
  gtsam::Key key9 = gtsam::Symbol('d', 9);
  EXPECT_EQ(result.size(), size_t(10));
  EXPECT_TRUE(gtsam::assert_equal(gtsam::Pose3(), result.at<gtsam::Pose3>(key0)));
  EXPECT_TRUE(gtsam::assert_equal(
      gtsam::Pose3(gtsam::Rot3(0, 1, 0, 0), gtsam::Point3(9.0, 0.09, -0.09)),
      result.at<gtsam::Pose3>(key9),
      1.0e-05));
}

/* ************************************************************************* */
TEST(RpgoLeastSquares3D, LevenbergMarquardt) {
  RpgoConfig config;
  config.solver_type = RpgoConfig::SolverType::LEAST_SQUARES;
  config.solver_config.least_squares_option = LeastSquaresOption::LM;

  Rpgo test(config);

  // load graph
  std::string g2o_file = std::string(DATASET_PATH) + "/test_3d.g2o";
  test.loadG2o(g2o_file, true);
  test.fixFirstPose(true);
  test.run();

  const auto& result = test.getResult();

  gtsam::Key key0 = gtsam::Symbol('d', 0);
  gtsam::Key key9 = gtsam::Symbol('d', 9);
  EXPECT_EQ(result.size(), size_t(10));
  EXPECT_TRUE(gtsam::assert_equal(gtsam::Pose3(), result.at<gtsam::Pose3>(key0)));
  EXPECT_TRUE(gtsam::assert_equal(
      gtsam::Pose3(gtsam::Rot3(0, 1, 0, 0), gtsam::Point3(9.0, 0.09, -0.09)),
      result.at<gtsam::Pose3>(key9),
      1.0e-05));
}

/* ************************************************************************* */
TEST(RpgoLeastSquares3D, Dogleg) {
  RpgoConfig config;
  config.solver_type = RpgoConfig::SolverType::LEAST_SQUARES;
  config.solver_config.least_squares_option = LeastSquaresOption::DOGLEG;

  Rpgo test(config);

  // load graph
  std::string g2o_file = std::string(DATASET_PATH) + "/test_3d.g2o";
  test.loadG2o(g2o_file, true);
  test.fixFirstPose(true);
  test.run();

  const auto& result = test.getResult();

  gtsam::Key key0 = gtsam::Symbol('d', 0);
  gtsam::Key key9 = gtsam::Symbol('d', 9);
  EXPECT_EQ(result.size(), size_t(10));
  EXPECT_TRUE(gtsam::assert_equal(gtsam::Pose3(), result.at<gtsam::Pose3>(key0)));
  EXPECT_TRUE(gtsam::assert_equal(
      gtsam::Pose3(gtsam::Rot3(0, 1, 0, 0), gtsam::Point3(9.0, 0.09, -0.09)),
      result.at<gtsam::Pose3>(key9),
      1.0e-05));
}

/* ************************************************************************* */
