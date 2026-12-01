#pragma once

#include "legged_interface/initialization/GaitSchedule.hpp"
#include "legged_interface/optimization/QPProblem.hpp"
#include "legged_interface/trajectory/QuinticSpline.hpp"

namespace wql {

using WheelPositions = std::array<Vector3, kLegCount>;

struct SupportPolygon {
    MatrixX outward;
    VectorX offset;
    [[nodiscard]] bool valid() const { return offset.size() >= 3; }
};

[[nodiscard]] SupportPolygon supportPolygon(const WheelPositions& points, const SupportMask& mask);
void addBounds(QPProblem& qp, const MatrixX& map, const VectorX& lower, const VectorX& upper);
void constrainZmp(QPProblem& qp, const AffinePoint& com, const SupportPolygon& support,
                  double height_m, double margin_m);

}  // namespace wql
