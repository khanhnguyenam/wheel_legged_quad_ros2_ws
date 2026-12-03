#pragma once

#include <Eigen/Core>

namespace legged {
// Given tau = map*x + bias, fill the ordered inequalities
// [map; -map]*x <= [limit-bias; limit+bias] without allocating in the helper.
inline void writeTorqueBounds(const Eigen::Ref<const Eigen::MatrixXd>& map,
                              const Eigen::Ref<const Eigen::VectorXd>& bias,
                              const Eigen::Ref<const Eigen::VectorXd>& limit,
                              Eigen::Ref<Eigen::MatrixXd> rows, Eigen::Ref<Eigen::VectorXd> upper) {
  const Eigen::Index n = limit.size();
  rows.topRows(n) = map;
  rows.bottomRows(n) = -map;
  upper.head(n) = limit - bias;
  upper.tail(n) = limit + bias;
}
}  // namespace legged
