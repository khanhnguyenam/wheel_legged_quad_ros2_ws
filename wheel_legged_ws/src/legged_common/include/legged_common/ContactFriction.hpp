#pragma once

#include <Eigen/Core>

namespace legged {
// Rows A satisfy A*f <= 0 in a local contact basis. The slope is supplied
// explicitly: the existing legged and wheel solvers use different pyramids.
enum class FrictionRowOrder { NormalFirst, NormalLast };
inline Eigen::Matrix<double, 5, 3> frictionPyramid(double slope, FrictionRowOrder order) {
  Eigen::Matrix<double, 5, 3> result;
  const int normal = order == FrictionRowOrder::NormalFirst ? 0 : 4;
  const int tangential = order == FrictionRowOrder::NormalFirst ? 1 : 0;
  result.row(normal) << 0., 0., -1.;
  result.row(tangential) << 1., 0., -slope;
  result.row(tangential + 1) << -1., 0., -slope;
  result.row(tangential + 2) << 0., 1., -slope;
  result.row(tangential + 3) << 0., -1., -slope;
  return result;
}
}  // namespace legged
