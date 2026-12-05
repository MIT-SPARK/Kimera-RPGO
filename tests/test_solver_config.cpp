#include <gtest/gtest.h>
#include <gtsam/geometry/Pose2.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/slam/PriorFactor.h>

#include <type_traits>

#include "kimera_rpgo/rpgo.h"

namespace kimera_rpgo {
namespace {

static_assert(std::is_standard_layout_v<SolverConfig>);
static_assert(std::is_trivially_copyable_v<SolverConfig>);

void addPose(Rpgo& optimizer) {
  gtsam::Values initial;
  initial.insert(0, gtsam::Pose2(5, 0, 0));
  gtsam::NonlinearFactorGraph factors;
  factors.emplace_shared<gtsam::PriorFactor<gtsam::Pose2>>(
      0, gtsam::Pose2(), gtsam::noiseModel::Isotropic::Sigma(3, 1));
  optimizer.addValues(initial);
  optimizer.addFactors(factors);
}

TEST(SolverConfiguration, OwnsAnIndependentSnapshot) {
  RpgoConfig config;
  config.print_summary = false;
  config.solver_config.levenberg_marquardt.optimizer.max_iterations = 0;
  Rpgo limited(config, false);
  config.solver_config.levenberg_marquardt.optimizer.max_iterations = 100;
  Rpgo converged(config, false);
  addPose(limited);
  addPose(converged);
  limited.run();
  converged.run();
  EXPECT_DOUBLE_EQ(limited.getResult().at<gtsam::Pose2>(0).x(), 5);
  EXPECT_NEAR(converged.getResult().at<gtsam::Pose2>(0).x(), 0, 1e-4);
}

TEST(SolverConfiguration, CallbackIsPrivateToEachSolver) {
  RpgoConfig config;
  config.print_summary = false;
  Rpgo first(config, false);
  Rpgo second(config, false);
  size_t calls = 0;
  first.setIterationCallback([&calls](size_t, double, double) { ++calls; });
  addPose(first);
  addPose(second);
  first.run();
  ASSERT_GT(calls, 0);
  const auto previous = calls;
  second.run();
  EXPECT_EQ(calls, previous);
  EXPECT_NEAR(second.getResult().at<gtsam::Pose2>(0).x(), 0, 1e-4);
}

TEST(SolverConfiguration, LevenbergMarquardtDampingControlsTheFirstStep) {
  RpgoConfig config;
  config.print_summary = false;
  config.solver_config.levenberg_marquardt.optimizer.max_iterations = 1;
  Rpgo undamped(config, false);
  config.solver_config.levenberg_marquardt.lambda_initial = 1e4;
  Rpgo damped(config, false);
  addPose(undamped);
  addPose(damped);
  undamped.run();
  damped.run();
  EXPECT_LT(undamped.getResult().at<gtsam::Pose2>(0).x(), 1e-3);
  EXPECT_GT(damped.getResult().at<gtsam::Pose2>(0).x(), 4);
}

TEST(SolverConfiguration, DoglegRadiusControlsTheFirstStep) {
  RpgoConfig config;
  config.print_summary = false;
  config.solver_config.least_squares_option = LeastSquaresOption::DOGLEG;
  config.solver_config.dogleg.optimizer.max_iterations = 1;
  config.solver_config.dogleg.delta_initial = 0.25;
  Rpgo small_step(config, false);
  config.solver_config.dogleg.delta_initial = 1.5;
  Rpgo large_step(config, false);
  addPose(small_step);
  addPose(large_step);
  small_step.run();
  large_step.run();
  EXPECT_NEAR(small_step.getResult().at<gtsam::Pose2>(0).x(), 4.75, 1e-6);
  EXPECT_NEAR(large_step.getResult().at<gtsam::Pose2>(0).x(), 3.5, 1e-6);
}

TEST(SolverConfiguration, RejectsUnsupportedGradient) {
  RpgoConfig config;
  config.solver_type = RpgoConfig::SolverType::GRADIENT;
  config.solver_config.gradient_option = GradientOption::GRADIENT;
  Rpgo optimizer(config, false);
  addPose(optimizer);
  EXPECT_THROW(optimizer.run(), std::logic_error);
}

TEST(SolverConfiguration, RejectsUnsupportedGncLoss) {
  RpgoConfig config;
  config.solver_config.use_gnc = true;
  config.solver_config.gnc_params.robust_cost = LossType::HUBER;
  Rpgo optimizer(config, false);
  addPose(optimizer);
  EXPECT_THROW(optimizer.run(), std::invalid_argument);
}

TEST(SolverConfiguration, RejectsInvalidOptimizerTolerance) {
  RpgoConfig config;
  config.solver_config.levenberg_marquardt.optimizer.relative_error_tol = -1;
  Rpgo optimizer(config, false);
  addPose(optimizer);
  EXPECT_THROW(optimizer.run(), std::invalid_argument);
}

TEST(SolverConfiguration, RejectsInvalidLevenbergMarquardtDamping) {
  RpgoConfig config;
  config.solver_config.levenberg_marquardt.lambda_factor = 0;
  Rpgo optimizer(config, false);
  addPose(optimizer);
  EXPECT_THROW(optimizer.run(), std::invalid_argument);
}

TEST(SolverConfiguration, RejectsInvalidDoglegRadius) {
  RpgoConfig config;
  config.solver_config.least_squares_option = LeastSquaresOption::DOGLEG;
  config.solver_config.dogleg.delta_initial = -1;
  Rpgo optimizer(config, false);
  addPose(optimizer);
  EXPECT_THROW(optimizer.run(), std::invalid_argument);
}

}  // namespace
}  // namespace kimera_rpgo
