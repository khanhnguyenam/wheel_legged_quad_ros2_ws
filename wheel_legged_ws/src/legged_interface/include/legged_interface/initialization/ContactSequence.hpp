#pragma once

#include "legged_interface/initialization/GaitSchedule.hpp"

namespace wql {

struct ContactInterval {
    SupportMask support{};
    double duration_s{};
};

// Reference schedules mapped from RF/LF/RH/LH to B2W's FR/FL/RR/RL.
// The B2W runtime retimes supported patterns through gaitProfile().
[[nodiscard]] std::span<const ContactInterval> referenceContactSequence(std::string_view name);

struct WheelAirWindow {
    double elapsed_before_phase_s{};
    double remaining_from_phase_s{};
};

// A contiguous AIR window may cross phase boundaries or the end of a cycle.
[[nodiscard]] std::optional<WheelAirWindow> wheelAirWindow(
    std::span<const ContactInterval> sequence, std::size_t phase, LegId leg);

}  // namespace wql
