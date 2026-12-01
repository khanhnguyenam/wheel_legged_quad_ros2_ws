# pragma once

# include <Eigen/Core>

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <string_view>

namespace wql {

    inline constexpr std::size_t kLegCount{4};

    enum class LegId : std::uint8_t {
        RightFront = 0,
        LeftFront = 1,
        RightRear = 2,
        LeftRear = 3
    };

    [[nodiscard]] inline constexpr std::size_t toIndex(LegId leg) noexcept {
        return static_cast<std::size_t>(leg);
    }

    [[nodiscard]] inline constexpr std::string_view toString(LegId leg) noexcept {
        switch (leg) {
            case LegId::RightFront: return "right_front";
            case LegId::LeftFront: return "left_front";
            case LegId::RightRear: return "right_rear";
            case LegId::LeftRear: return "left_rear";
        }
        return "unknown";
    }

    enum class FrameKind : std::uint8_t {
        World,
        Base,
        Plan,
        WheelPlan,
        LegFixedContact,
        WheelFixedContact
    };

    [[nodiscard]] inline constexpr std::string_view toString(const FrameKind frame) noexcept {
        switch (frame) {
            case FrameKind::World: return "world";
            case FrameKind::Base: return "base";
            case FrameKind::Plan: return "plan";
            case FrameKind::WheelPlan: return "wheel_plan";
            case FrameKind::LegFixedContact: return "leg_fixed_contact";
            case FrameKind::WheelFixedContact: return "wheel_fixed_contact";
        }
        return "unknown";
    }

    [[nodiscard]] inline bool isRotationMatrix(const Eigen::Matrix3d& rotation, const double tolerance) {
        if (!rotation.allFinite() || !std::isfinite(tolerance)
            || tolerance <= 0.0 || tolerance >= 1.0) {
            return false;
        }

        const Eigen::Matrix3d identity = Eigen::Matrix3d::Identity();
        const Eigen::Matrix3d orthogonality_error = rotation.transpose() * rotation - identity;

        return orthogonality_error.norm() <= tolerance && std::abs(rotation.determinant() - 1.0) <= tolerance;
    }


} // namespace wql
