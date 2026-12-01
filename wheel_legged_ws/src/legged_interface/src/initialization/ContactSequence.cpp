#include "legged_interface/initialization/ContactSequence.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace wql {
namespace {

constexpr SupportMask fr_rl{true, false, false, true};
constexpr SupportMask fl_rr{false, true, true, false};
constexpr SupportMask left{false, true, false, true};
constexpr SupportMask right{true, false, true, false};
constexpr SupportMask stance{true, true, true, true};
constexpr SupportMask flight{false, false, false, false};
constexpr SupportMask fr_fl_rr{true, true, true, false};
constexpr SupportMask fr_rr_rl{true, false, true, true};
constexpr SupportMask fr_fl_rl{true, true, false, true};
constexpr SupportMask fl_rr_rl{false, true, true, true};

constexpr auto idle = std::to_array<ContactInterval>({{stance, .50}});
constexpr auto trot = std::to_array<ContactInterval>({{fl_rr, .35}, {fr_rl, .35}});
constexpr auto standing_trot = std::to_array<ContactInterval>({
    {fl_rr, .30}, {stance, .05}, {fr_rl, .30}, {stance, .05}});
constexpr auto flying_trot = std::to_array<ContactInterval>({
    {fl_rr, .27}, {flight, .03}, {fr_rl, .27}, {flight, .03}});
constexpr auto pace = std::to_array<ContactInterval>({
    {left, .28}, {flight, .02}, {right, .28}, {flight, .02}});
constexpr auto standing_pace = std::to_array<ContactInterval>({
    {left, .30}, {stance, .05}, {right, .30}, {stance, .05}});
constexpr auto dynamic_walk = std::to_array<ContactInterval>({
    {fr_fl_rr, .20}, {right, .10}, {fr_rr_rl, .20}, {fr_fl_rl, .20}, {left, .10}, {fl_rr_rl, .20}});
constexpr auto static_walk = std::to_array<ContactInterval>({
    {fr_fl_rr, .30}, {fr_rr_rl, .30}, {fr_fl_rl, .30}, {fl_rr_rl, .30}});
constexpr auto amble = std::to_array<ContactInterval>({
    {fr_rl, .15}, {left, .25}, {fl_rr, .15}, {right, .25}});
constexpr auto lindyhop = std::to_array<ContactInterval>({
    {fl_rr, .35}, {stance, .10}, {fr_rl, .35}, {stance, .10}, {left, .225}, {right, .225},
    {left, .35}, {stance, .10}, {right, .225}, {left, .225}, {right, .35}, {stance, .10}});
constexpr auto skipping = std::to_array<ContactInterval>({
    {fl_rr, .27}, {flight, .03}, {fl_rr, .27}, {flight, .03},
    {fr_rl, .27}, {flight, .03}, {fr_rl, .27}, {flight, .03}});
constexpr auto pawup = std::to_array<ContactInterval>({{fr_rr_rl, 2.0}});

}  // namespace

std::span<const ContactInterval> referenceContactSequence(std::string_view name)
{
    using Entry = std::pair<std::string_view, std::span<const ContactInterval>>;
    constexpr std::array<Entry, 12> sequences{{
        {"stance", idle}, {"trot", trot}, {"standing_trot", standing_trot},
        {"flying_trot", flying_trot}, {"pace", pace}, {"standing_pace", standing_pace},
        {"dynamic_walk", dynamic_walk}, {"static_walk", static_walk}, {"amble", amble},
        {"lindyhop", lindyhop}, {"skipping", skipping}, {"pawup", pawup}}};
    for (const auto& [preset, schedule] : sequences) {
        if (preset == name) {
            return schedule;
        }
    }
    return {};
}

std::optional<WheelAirWindow> wheelAirWindow(
    std::span<const ContactInterval> sequence, std::size_t phase, LegId leg)
{
    const auto wheel = toIndex(leg);
    if (phase >= sequence.size() || wheel >= kLegCount || sequence[phase].support[wheel]
        || std::any_of(sequence.begin(), sequence.end(), [](const ContactInterval& mode) {
            return !std::isfinite(mode.duration_s) || mode.duration_s <= 0.0;
        })
        || std::none_of(sequence.begin(), sequence.end(), [wheel](const ContactInterval& mode) {
            return mode.support[wheel];
        })) {
        return std::nullopt;
    }
    WheelAirWindow result;
    const auto count = sequence.size();
    for (auto previous = (phase + count - 1) % count; !sequence[previous].support[wheel];
         previous = (previous + count - 1) % count) {
        result.elapsed_before_phase_s += sequence[previous].duration_s;
    }
    for (auto upcoming = phase; !sequence[upcoming].support[wheel]; upcoming = (upcoming + 1) % count) {
        result.remaining_from_phase_s += sequence[upcoming].duration_s;
    }
    return result;
}

}  // namespace wql
