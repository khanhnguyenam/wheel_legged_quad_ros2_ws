// Provides the contact-state interface name and a typed ROS 2 state-interface handle.

#pragma once

#include <hardware_interface/loaned_state_interface.hpp>

namespace legged {

inline constexpr char kContactStateInterface[] = "contact";

class ContactSensorHandle {
 public:
  explicit ContactSensorHandle(const hardware_interface::LoanedStateInterface& state) : state_(&state) {}

  bool isContact() const { return state_->get_value() > 0.5; }

 private:
  const hardware_interface::LoanedStateInterface* state_;
};

}  // namespace legged
