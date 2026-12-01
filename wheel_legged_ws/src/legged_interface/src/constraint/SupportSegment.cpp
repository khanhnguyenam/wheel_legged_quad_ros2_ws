#include "legged_interface/constraint/SupportSegment.hpp"

#include <cmath>

namespace wql {

std::optional<SupportSegment> supportSegment(const WheelPositions& points, const SupportMask& mask)
{
    std::array<Eigen::Vector2d, 2> vertices;
    std::size_t count = 0;
    for (std::size_t i = 0; i < points.size(); ++i) {
        if (mask[i]) {
            if (count == vertices.size() || !points[i].allFinite()) {
                return std::nullopt;
            }
            vertices[count++] = points[i].head<2>();
        }
    }
    if (count != vertices.size()) {
        return std::nullopt;
    }
    const Eigen::Vector2d edge = vertices[1] - vertices[0];
    const double length = edge.norm();
    if (length < 0.05 || !std::isfinite(length)) {
        return std::nullopt;
    }
    const Eigen::Vector2d tangent = edge / length;
    return SupportSegment{(vertices[0] + vertices[1]) / 2.0, tangent,
                          Eigen::Vector2d(-tangent.y(), tangent.x()), length / 2.0};
}

void constrainZmpSegment(QPProblem& qp, const AffinePoint& com, const SupportSegment& support,
                         double height_m, double transverse_tolerance_m)
{
    Eigen::Matrix2d axis;
    axis.row(0) = support.tangent.transpose();
    axis.row(1) = support.normal.transpose();
    const double scale = height_m / (9.81 + com.nominal.a.z());
    const Eigen::Vector2d initial = axis
        * (com.nominal.p.head<2>() - scale * com.nominal.a.head<2>() - support.center);
    const MatrixX jacobian = axis * (com.position.topRows(2) - scale * com.acceleration.topRows(2));
    const Eigen::Vector2d radius{support.half_length - 0.025, transverse_tolerance_m};
    addBounds(qp, jacobian, -radius - initial, radius - initial);
}

bool readyForPairLift(const TrajectoryPoint& com, const SupportSegment& support)
{
    const Eigen::Vector2d displacement = com.p.head<2>() - support.center;
    return std::abs(support.normal.dot(displacement)) < 0.010
        && std::abs(support.normal.dot(com.v.head<2>())) < 0.035
        && std::abs(support.tangent.dot(displacement)) < support.half_length - 0.045;
}

}  // namespace wql
