#pragma once

#include "legged_interface/constraint/TrajectoryConstraints.hpp"

namespace wql {

struct SupportSegment {
    Eigen::Vector2d center;
    Eigen::Vector2d tangent;
    Eigen::Vector2d normal;
    double half_length{};
};

[[nodiscard]] std::optional<SupportSegment> supportSegment(const WheelPositions& points,
                                                           const SupportMask& mask);
void constrainZmpSegment(QPProblem& qp, const AffinePoint& com, const SupportSegment& support,
                         double height_m, double transverse_tolerance_m);
[[nodiscard]] bool readyForPairLift(const TrajectoryPoint& com, const SupportSegment& support);

}  // namespace wql
