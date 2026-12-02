#pragma once

#include <Eigen/Core>
#include <array>

namespace wql {
// Interpolate between the current and predicted stopping footprint before
// correcting the nominal ballistic stopping point toward its center.
inline Eigen::Vector3d brakeTarget(const Eigen::Vector3d& position, const Eigen::Vector3d& velocity,
                                   double duration, const std::array<Eigen::Vector3d, 4>& contacts,
                                   const std::array<Eigen::Vector3d, 4>& finalContacts, double preview) {
    Eigen::Vector3d center = Eigen::Vector3d::Zero();
    for (std::size_t i = 0; i < contacts.size(); ++i) {
        center += ((1.0 - preview) * contacts[i] + preview * finalContacts[i]) / contacts.size();
    }
    Eigen::Vector3d target = position + .5 * duration * velocity;
    target.head<2>() += .50 * (center.head<2>() - target.head<2>());
    return target;
}
}  // namespace wql
