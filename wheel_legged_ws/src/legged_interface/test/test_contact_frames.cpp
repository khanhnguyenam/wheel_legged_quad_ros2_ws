#include "legged_interface/constraint/ContactFrames.hpp"
#include "legged_interface/SyntheticRobotModel.hpp"
#include "legged_interface/TerrainPlane.hpp"

#include <gtest/gtest.h>

#include <array>
#include <limits>

namespace wql {
namespace {

TEST(ContactFramesTest, HorizontalPlaneProducesExpectedPose) {
    Plane terrain;
    terrain.valid = true;
    ContactFrameParameters parameters;
    parameters.wheel_radius_m = 0.2;

    const ContactFrameResult result = makeContactFrame(
        terrain, Vector3{1.0, 2.0, 0.5}, Vector3::UnitY(), parameters);
    ASSERT_TRUE(static_cast<bool>(result)) << result.status.message;
    EXPECT_TRUE(result.R_WC.isApprox(Matrix3::Identity(), 1.0e-12));
    EXPECT_TRUE(result.pose_W.position.isApprox(
        Vector3(1.0, 2.0, 0.3), 1.0e-12));
    EXPECT_TRUE(result.radius_direction_W.isApprox(
        -Vector3::UnitZ(), 1.0e-12));
}

TEST(ContactFramesTest, InclinedPlaneHasRightHandedOrthonormalAxes) {
    Plane terrain;
    terrain.normal_W = Vector3{-0.3, 0.1, 1.0}.normalized();
    terrain.valid = true;

    const ContactFrameResult result = makeContactFrame(
        terrain, Vector3{0.0, 0.0, 0.5}, Vector3::UnitY());
    ASSERT_TRUE(static_cast<bool>(result)) << result.status.message;
    EXPECT_TRUE(isRotationMatrix(result.R_WC, 1.0e-12));
    EXPECT_TRUE(result.R_WC.col(2).isApprox(terrain.normal_W, 1.0e-12));
    EXPECT_NEAR(result.R_WC.col(0).dot(terrain.normal_W), 0.0, 1.0e-12);
    EXPECT_NEAR(result.radius_direction_W.dot(Vector3::UnitY()),
                0.0, 1.0e-12);
    EXPECT_NEAR(result.radius_direction_W.norm(), 1.0, 1.0e-12);
    EXPECT_TRUE(result.pose_W.orientation.toRotationMatrix()
                    .isApprox(result.R_WC, 1.0e-12));
}

TEST(ContactFramesTest, RejectsDegenerateAxisInvalidPlaneAndRadius) {
    Plane terrain;
    terrain.valid = true;
    EXPECT_FALSE(static_cast<bool>(makeContactFrame(
        terrain, Vector3::Zero(), Vector3::UnitZ())));
    EXPECT_FALSE(static_cast<bool>(makeContactFrame(
        terrain, Vector3::Zero(), Vector3::Zero())));

    Plane invalid_plane;
    EXPECT_FALSE(static_cast<bool>(makeContactFrame(
        invalid_plane, Vector3::Zero(), Vector3::UnitY())));

    ContactFrameParameters parameters;
    parameters.wheel_radius_m = -0.1;
    EXPECT_FALSE(static_cast<bool>(makeContactFrame(
        terrain, Vector3::Zero(), Vector3::UnitY(), parameters)));
    parameters = {};
    parameters.maximum_plane_distance_m = -0.01;
    EXPECT_FALSE(static_cast<bool>(makeContactFrameAtPoint(
        terrain, Vector3::Zero(), Vector3::UnitY(), parameters)));

    const Vector3 enormous_axis{
        std::numeric_limits<double>::max(),
        std::numeric_limits<double>::max(), 0.0};
    EXPECT_FALSE(static_cast<bool>(makeContactFrame(
        terrain, Vector3::Zero(), enormous_axis)));
}

TEST(ContactFramesTest, ContactPointLiesOnFittedPlaneForConsistentWheelCenter) {
    const std::array<Vector3, 4> contact_points{
        Vector3{-1.0, -1.0, -0.1}, Vector3{1.0, -1.0, 0.3},
        Vector3{-1.0, 1.0, -0.3}, Vector3{1.0, 1.0, 0.1}};
    const TerrainPlaneFitResult fit = fitTerrainPlane(contact_points);
    ASSERT_TRUE(static_cast<bool>(fit)) << fit.status.message;

    ContactFrameParameters parameters;
    parameters.wheel_radius_m = 0.2;
    const Vector3 wheel_axis_y_W = Vector3::UnitY();
    const Vector3 radial =
        (-fit.plane.normal_W
         + fit.plane.normal_W.dot(wheel_axis_y_W) * wheel_axis_y_W)
            .normalized();
    const Vector3 expected_contact_W = contact_points[0];
    const Vector3 wheel_center_W =
        expected_contact_W - parameters.wheel_radius_m * radial;

    const ContactFrameResult frame = makeContactFrame(
        fit.plane, wheel_center_W, wheel_axis_y_W, parameters);
    ASSERT_TRUE(static_cast<bool>(frame)) << frame.status.message;
    EXPECT_TRUE(frame.pose_W.position.isApprox(expected_contact_W, 1.0e-12));
    EXPECT_NEAR(fit.plane.normal_W.dot(
        frame.pose_W.position - fit.plane.point_W), 0.0, 1.0e-12);
}

TEST(ContactFramesTest, AcceptsGeometryFromAllFourSyntheticLegs) {
    GeneralizedState state;
    state.p_WB = Vector3{0.0, 0.0, 0.5};
    state.q_joint = VectorX::Zero(16);
    state.dq_joint = VectorX::Zero(16);

    SyntheticRobotModel model;
    const RobotModelEvaluation evaluation = model.evaluate(state);
    ASSERT_TRUE(static_cast<bool>(evaluation)) << evaluation.status.message;

    Plane terrain;
    terrain.valid = true;
    for (std::size_t leg = 0; leg < kLegCount; ++leg) {
        const ContactFrameResult frame = makeContactFrame(
            terrain,
            evaluation.data.wheel_center[leg].pose_W.position,
            evaluation.data.wheel_axis_y_W[leg]);
        ASSERT_TRUE(static_cast<bool>(frame))
            << "leg=" << leg << ": " << frame.status.message;
        EXPECT_TRUE(isRotationMatrix(frame.R_WC, 1.0e-10));
    }
}

}  // namespace
}  // namespace wql
