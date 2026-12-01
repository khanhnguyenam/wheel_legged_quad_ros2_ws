#include "legged_interface/initialization/GaitSchedule.hpp"

#include <algorithm>

namespace wql {
namespace {

// Indices follow FR, FL, RR, RL in the B2W generalized state.
constexpr SupportMask kAll{true, true, true, true};
constexpr std::array<SupportMask, 4> kCrawl{{
    {false, true, true, true}, {true, true, true, false},
    {true, false, true, true}, {true, true, false, true}}};
constexpr std::array<SupportMask, 2> kDiagonal{{
    {false, true, true, false}, {true, false, false, true}}};
constexpr std::array<SupportMask, 2> kLateral{{
    {false, true, false, true}, {true, false, true, false}}};
constexpr std::array<SupportMask, 1> kPawUp{{{true, false, true, true}}};

constexpr std::array<std::string_view, 12> kNames{
    "drive", "crawl", "hybrid_crawl", "stance", "static_walk", "pawup",
    "standing_trot", "hybrid_trot", "standing_pace", "trot", "wheel_legged_walk", "wheel_legged_trot"};

}  // namespace

std::optional<GaitPattern> parseGait(std::string_view name)
{
    for (std::size_t i = 0; i < kNames.size(); ++i) {
        if (kNames[i] == name) {
            return static_cast<GaitPattern>(i);
        }
    }
    return std::nullopt;
}

std::string_view gaitName(GaitPattern gait)
{
    const auto index = static_cast<std::size_t>(gait);
    return index < kNames.size() ? kNames[index] : std::string_view{};
}

GaitProfile gaitProfile(GaitPattern pattern)
{
    switch (pattern) {
        case GaitPattern::Drive:
        case GaitPattern::Stance:
            return {};
        case GaitPattern::Crawl:
        case GaitPattern::StaticWalk:
            return {kCrawl};
        case GaitPattern::HybridCrawl:
            return {kCrawl, 1.40, 0.90, 0.0, true, true};
        case GaitPattern::WheelLeggedWalk:
            return {kCrawl, .83, .74, 0.0, true, false};
        case GaitPattern::WheelLeggedTrot:
            return {kDiagonal, 1.20, .76, 0.0, true, false};
        case GaitPattern::PawUp:
            return {kPawUp, 1.40, 2.90, 2.0};
        case GaitPattern::StandingTrot:
            return {kDiagonal, 1.60, 0.88};
        case GaitPattern::HybridTrot:
            return {kDiagonal, 1.60, 0.88, 0.0, true, true};
        case GaitPattern::Trot:
            return {kDiagonal, 1.45, 0.65};
        case GaitPattern::StandingPace:
            return {kLateral, 2.8, 0.32};
    }
    return {};
}

bool usesSupportPair(GaitPattern pattern)
{
    const auto profile = gaitProfile(pattern);
    return !profile.step_support.empty()
        && std::count(profile.step_support.front().begin(), profile.step_support.front().end(), true) == 2;
}

SupportMask GaitSchedule::support() const
{
    return phase == GaitPhase::Swing || phase == GaitPhase::Touchdown ? nextSupport() : kAll;
}

SupportMask GaitSchedule::nextSupport() const
{
    if (phase == GaitPhase::Shift || phase == GaitPhase::Swing || phase == GaitPhase::Touchdown) {
        if (step_support) {
            return *step_support;
        }
        auto result = kAll;
        if (toIndex(swing_leg) < result.size()) {
            result[toIndex(swing_leg)] = false;
        }
        return result;
    }
    return kAll;
}

LegId nextCrawlLeg(LegId leg)
{
    for (std::size_t i = 0; i < kCrawl.size(); ++i) {
        if (!kCrawl[i][toIndex(leg)]) {
            const auto& next = kCrawl[(i + 1) % kCrawl.size()];
            for (std::size_t j = 0; j < next.size(); ++j) {
                if (!next[j]) {
                    return static_cast<LegId>(j);
                }
            }
        }
    }
    return LegId::RightFront;
}

}  // namespace wql
