#include <gtest/gtest.h>
#include <gtsam/base/numericalDerivative.h>

#include <cmath>

#include "kimera_rpgo/pose_graph_4dof.h"

namespace kimera_rpgo {
namespace {

using gtsam::Pose3;
using gtsam::Pose4DoF;

TEST(PoseGraph4DoF, NoiseProjectionAccountsForSourceTilt) {
  const auto pitch = 0.2;
  const auto roll = -0.3;
  const Pose3 source(gtsam::Rot3::Ypr(0.7, pitch, roll), {1.0, 2.0, 3.0});
  gtsam::Matrix6 covariance = gtsam::Matrix6::Identity();
  covariance.diagonal() << 0.02, 0.03, 0.07, 0.1, 0.2, 0.3;
  covariance(2, 3) = 0.01;
  covariance(3, 2) = 0.01;
  const auto noise = projectBetweenNoise(
      source, Pose3(), gtsam::noiseModel::Gaussian::Covariance(covariance));
  const auto projected =
      dynamic_cast<const gtsam::noiseModel::Gaussian*>(noise.get())->covariance();
  gtsam::Matrix expected_jacobian = gtsam::Matrix::Zero(4, 6);
  expected_jacobian.topRightCorner<3, 3>() = gtsam::Rot3::Ypr(0, pitch, roll).matrix();
  expected_jacobian(3, 1) = std::sin(roll) / std::cos(pitch);
  expected_jacobian(3, 2) = std::cos(roll) / std::cos(pitch);
  const gtsam::Matrix4 expected =
      expected_jacobian * covariance * expected_jacobian.transpose();
  EXPECT_TRUE(projected.isApprox(expected, 1e-6));
}

TEST(PoseGraph4DoF, BetweenDerivativeAtNonzeroResidual) {
  const Pose4DoF from(1, 2, 3, 0.7, 0.2, -0.3);
  const Pose4DoF to(2, -1, 0.5, -0.4, -0.1, 0.4);
  const Pose4BetweenFactor factor(0,
                                  1,
                                  Pose4DoF(0.2, 0.3, 0.1, 0.5),
                                  gtsam::noiseModel::Isotropic::Variance(4, 0.1));
  gtsam::Matrix H1, H2;
  factor.evaluateError(from, to, H1, H2);
  const std::function<gtsam::Vector4(const Pose4DoF&, const Pose4DoF&)> error =
      [&](const auto& a, const auto& b) { return factor.evaluateError(a, b); };
  EXPECT_TRUE(
      H1.isApprox((gtsam::numericalDerivative21<gtsam::Vector4, Pose4DoF, Pose4DoF>(
                      error, from, to)),
                  1e-6));
  EXPECT_TRUE(
      H2.isApprox((gtsam::numericalDerivative22<gtsam::Vector4, Pose4DoF, Pose4DoF>(
                      error, from, to)),
                  1e-6));
}

TEST(PoseGraph4DoF, ProjectionUsesGravityAlignedSourceFrame) {
  const Pose3 source(gtsam::Rot3::Ypr(0.7, 0.2, -0.3), {1.0, 2.0, 3.0});
  const Pose3 measurement(gtsam::Rot3::Ypr(-0.2, 0.1, 0.4), {0.5, -0.2, 0.7});
  const auto target = source.compose(measurement);
  const auto projected = projectBetween(source, measurement);
  const auto expected_translation =
      gtsam::Rot3::Yaw(source.rotation().yaw())
          .unrotate(target.translation() - source.translation());
  EXPECT_TRUE(projected.translation().isApprox(expected_translation, 1e-9));
  EXPECT_NEAR(projected.yaw(), target.rotation().yaw() - source.rotation().yaw(), 1e-9);
}

TEST(PoseGraph4DoF, Pose3EstimatesPreserveMixedValuesAndTilt) {
  const Pose3 full(gtsam::Rot3::Ypr(0.2, -0.4, 0.3), {1.0, 2.0, 3.0});
  const Pose4DoF reduced(2.0, -1.0, 0.5, 0.7, 0.2, -0.3);
  gtsam::Values values;
  values.insert(7, full);
  values.insert(42, reduced);
  const auto converted = pose3Estimates(values);
  ASSERT_EQ(converted.size(), 2u);
  EXPECT_TRUE(converted.at<Pose3>(7).equals(full));
  EXPECT_TRUE(converted.at<Pose3>(42).equals(reduced.pose()));
}

}  // namespace
}  // namespace kimera_rpgo
