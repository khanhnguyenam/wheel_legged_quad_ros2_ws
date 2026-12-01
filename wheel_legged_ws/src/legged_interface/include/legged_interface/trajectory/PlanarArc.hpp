#pragma once

#include "legged_interface/trajectory/QuinticSpline.hpp"

#include <optional>

namespace wql {

struct PlanarCommand {
    double forward_mps{};
    double yaw_rad_s{};
    double lateral_mps{};
};

struct HeadingSample {
    double angle_rad{};
    double rate_rad_s{};
    double acceleration_rad_s2{};
};

// Integrates forward and yaw rates in the rotating body frame. The rigid
// footprint includes lateral tread motion when a fixed-axle base turns.
class PlanarArc {
public:
    PlanarArc(double duration, const Vector3& origin_W, const Vector3& forward_W,
              PlanarCommand command, Vector3 center_correction_W = Vector3::Zero(),
              std::optional<PlanarCommand> initial_twist = std::nullopt);

    [[nodiscard]] HeadingSample heading(double time) const;
    [[nodiscard]] TrajectoryPoint point(const Vector3& initial_point_W, double time) const;
    [[nodiscard]] TrajectoryPoint center(double time) const { return point(origin_W_, time); }
    [[nodiscard]] TrajectoryPoint baseOffset(double time) const;
    [[nodiscard]] PlanarCommand twist(double time) const;
    [[nodiscard]] bool continuous() const { return continuous_; }
    [[nodiscard]] bool rotates() const { return rotates_; }
    [[nodiscard]] double duration() const { return motion_.duration(); }

private:
    QuinticSpline motion_;
    QuinticSpline correction_progress_;
    Vector3 origin_W_;
    Vector3 forward_W_;
    Vector3 center_correction_W_;
    bool continuous_;
    bool rotates_;
    bool proportional_rates_;
};

}  // namespace wql
