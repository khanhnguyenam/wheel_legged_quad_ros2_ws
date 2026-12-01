#pragma once

#include "legged_common/Types.hpp"

#include <optional>
#include <span>
#include <string_view>

namespace wql {

enum class GaitPattern {
    Drive, Crawl, HybridCrawl, Stance, StaticWalk, PawUp, StandingTrot, HybridTrot, StandingPace, Trot,
    WheelLeggedWalk, WheelLeggedTrot
};
[[nodiscard]] std::optional<GaitPattern> parseGait(std::string_view name);
[[nodiscard]] std::string_view gaitName(GaitPattern gait);

enum class GaitPhase { Hold, Roll, Shift, Swing, Touchdown, Brake };
using SupportMask = std::array<bool, kLegCount>;

struct GaitProfile {
    std::span<const SupportMask> step_support;
    double load_shift_s{1.40};
    double swing_s{0.90};
    double apex_hold_s{};
    bool rolling_support{};
    bool roll_before_step{};
};

[[nodiscard]] GaitProfile gaitProfile(GaitPattern pattern);
[[nodiscard]] bool usesSupportPair(GaitPattern pattern);
[[nodiscard]] constexpr bool usesWheelLegged(GaitPattern pattern)
{
    return pattern == GaitPattern::WheelLeggedWalk || pattern == GaitPattern::WheelLeggedTrot;
}

struct GaitSchedule {
    GaitPhase phase{GaitPhase::Hold};
    LegId swing_leg{LegId::RightFront};
    double duration{};
    GaitPattern pattern{GaitPattern::HybridCrawl};
    std::optional<SupportMask> step_support{};
    double lateral_placement_m{};
    bool side_stepping{};
    double swing_elapsed_s{};
    [[nodiscard]] SupportMask support() const;
    [[nodiscard]] SupportMask nextSupport() const;
};

[[nodiscard]] LegId nextCrawlLeg(LegId leg);

}  // namespace wql
