#pragma once

#include <pinocchio/multibody/model.hpp>

#include <set>
#include <stdexcept>
#include <string>
#include <vector>

namespace legged {
// Resolve configured names to actual Pinocchio joint IDs. Requiring model order
// is necessary for OCS2's packed state; the wheel model uses the returned map.
template <class Iterator>
std::vector<pinocchio::JointIndex> resolveJointIds(const pinocchio::Model& model, Iterator begin, Iterator end,
                                                   bool requireModelOrder) {
  std::vector<pinocchio::JointIndex> result;
  std::set<std::string> seen;
  pinocchio::JointIndex previous = 0;
  for (auto it = begin; it != end; ++it) {
    const std::string& name = *it;
    if (name.empty() || !seen.insert(name).second) throw std::invalid_argument("Joint names must be nonempty and unique");
    if (!model.existJointName(name)) throw std::invalid_argument("Joint is absent from Pinocchio model: " + name);
    const auto id = model.getJointId(name);
    if (model.nvs[id] != 1) throw std::invalid_argument("Joint must have one velocity DOF: " + name);
    if (requireModelOrder && id <= previous) throw std::invalid_argument("Joint names must follow Pinocchio model order");
    previous = id;
    result.push_back(id);
  }
  return result;
}
}  // namespace legged
