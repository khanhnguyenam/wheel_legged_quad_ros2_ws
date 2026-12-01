#include "legged_interface/constraint/TrajectoryConstraints.hpp"

#include <algorithm>

namespace wql {

SupportPolygon supportPolygon(const WheelPositions& points, const SupportMask& mask)
{
    using XY = Eigen::Vector2d;
    std::vector<XY> sorted;
    for (std::size_t i = 0; i < points.size(); ++i) {
        if (mask[i]) {
            if (!points[i].allFinite()) {
                return {};
            }
            sorted.push_back(points[i].head<2>());
        }
    }
    if (sorted.size() < 3) {
        return {};
    }
    std::sort(sorted.begin(), sorted.end(), [](const XY& a, const XY& b) {
        return a.x() < b.x() || (a.x() == b.x() && a.y() < b.y());
    });
    std::vector<XY> hull;
    const auto add = [&](const XY& p, std::size_t min_size) {
        while (hull.size() > min_size) {
            const XY e = hull.back() - hull[hull.size() - 2];
            const XY d = p - hull.back();
            if (e.x() * d.y() - e.y() * d.x() > 1e-10) {
                break;
            }
            hull.pop_back();
        }
        hull.push_back(p);
    };
    for (const auto& p : sorted) {
        add(p, 1);
    }
    const auto lower_size = hull.size();
    for (auto p = sorted.rbegin() + 1; p != sorted.rend(); ++p) {
        add(*p, lower_size);
    }
    hull.pop_back();
    if (hull.size() < 3) {
        return {};
    }
    SupportPolygon result{MatrixX(hull.size(), 2), VectorX(hull.size())};
    for (std::size_t i = 0; i < hull.size(); ++i) {
        const XY edge = hull[(i + 1) % hull.size()] - hull[i];
        const XY outward = XY(edge.y(), -edge.x()).normalized();
        result.outward.row(i) = outward.transpose();
        result.offset(i) = outward.dot(hull[i]);
    }
    return result;
}

namespace {
void addUpper(QPProblem& qp, const MatrixX& map, const VectorX& limit)
{
    const auto begin = qp.bineq.size();
    qp.Aineq.conservativeResize(begin + map.rows(), Eigen::NoChange);
    qp.bineq.conservativeResize(begin + map.rows());
    qp.Aineq.bottomRows(map.rows()) = map;
    qp.bineq.tail(map.rows()) = limit;
}
}  // namespace

void addBounds(QPProblem& qp, const MatrixX& map, const VectorX& lower, const VectorX& upper)
{
    addUpper(qp, map, upper);
    addUpper(qp, -map, -lower);
}

void constrainZmp(QPProblem& qp, const AffinePoint& com, const SupportPolygon& support,
                  double height_m, double margin_m)
{
    // Base spline vertical motion is prescribed, so this scale remains
    // constant with respect to the horizontal QP variables.
    const double zmp_factor = height_m / (9.81 + com.nominal.a.z());
    const Eigen::Vector2d nominal = (com.nominal.p - zmp_factor * com.nominal.a).head<2>();
    const MatrixX map = com.position.topRows(2) - zmp_factor * com.acceleration.topRows(2);
    addUpper(qp, support.outward * map,
             (support.offset - support.outward * nominal).array() - margin_m);
}

}  // namespace wql
