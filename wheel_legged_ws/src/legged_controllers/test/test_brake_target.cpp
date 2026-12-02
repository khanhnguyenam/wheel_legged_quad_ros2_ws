#include "legged_controllers/gait/BrakeTarget.hpp"
#include <gtest/gtest.h>

TEST(BrakeTarget, TracksThePredictedFootprintOfRollingWheels) {
    std::array<Eigen::Vector3d, 4> start{Eigen::Vector3d(.4,-.2,0), Eigen::Vector3d(.4,.2,0),
                                         Eigen::Vector3d(-.4,-.2,0), Eigen::Vector3d(-.4,.2,0)};
    auto end = start;
    for (auto& wheel : end) wheel.x() += .75;
    const Eigen::Vector3d com(0.,0.,.6), velocity(1.,0.,0.);
    const auto legacy = wql::brakeTarget(com, velocity, 1.5, start, end, 0.);
    const auto predicted = wql::brakeTarget(com, velocity, 1.5, start, end, 1.);
    EXPECT_NEAR(legacy.x(), .375, 1e-12);
    EXPECT_NEAR(predicted.x(), .75, 1e-12);
    EXPECT_NEAR(predicted.y(), 0., 1e-12);
    EXPECT_NEAR(predicted.z(), .6, 1e-12);
}
