#pragma once

#include "legged_common/Frames.hpp"

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <array>
#include <cstdint>

namespace wql {

    using Vector3 = Eigen::Vector3d;
    using Matrix3 = Eigen::Matrix3d;
    using VectorX = Eigen::VectorXd;
    using MatrixX = Eigen::MatrixXd;
    using Quaternion = Eigen::Quaterniond;

    struct Timestamp {
        static constexpr std::int64_t kInvalidNanoseconds{-1};

        std::int64_t nanoseconds{kInvalidNanoseconds};

        [[nodiscard]] constexpr bool isValid() const noexcept {
            return nanoseconds >= 0;
        }

        [[nodiscard]] double seconds() const noexcept {
            return static_cast<double>(nanoseconds) * 1.0e-9;
        }

        [[nodiscard]] friend constexpr bool operator==(
            const Timestamp& lhs,
            const Timestamp& rhs) noexcept = default;
    };

    struct Pose {
        Vector3 position{Vector3::Zero()};
        Quaternion orientation{Quaternion::Identity()};
    };

    struct Plane {
        Vector3 point_W{Vector3::Zero()};
        Vector3 normal_W{Vector3::UnitZ()};
        bool valid{false};
    };

    struct GeneralizedState {
        Vector3 p_WB{Vector3::Zero()};  // Position of the body in world frame
        Quaternion q_WB{Quaternion::Identity()};  // Orientation of the body in world frame
        VectorX q_joint{};  // Joint positions

        Vector3 v_WB{Vector3::Zero()};  // Linear velocity of the body in world frame
        Vector3 omega_B{Vector3::Zero()};  // Angular velocity of the base relative to world, expressed in frame B.
        VectorX dq_joint{};  // Joint velocities

        [[nodiscard]] Eigen::Index jointCount() const noexcept {
            return q_joint.size();
        }

        [[nodiscard]] bool hasConsistentJointDimensions() const noexcept {
            return q_joint.size() == dq_joint.size();
        }

        [[nodiscard]] VectorX configuration() const {
            VectorX q(7 + q_joint.size());
            q.segment<3>(0) = p_WB;

            // Canonical quaternion packing: [w, x, y, z].
            q(3) = q_WB.w();
            q(4) = q_WB.x();
            q(5) = q_WB.y();
            q(6) = q_WB.z();

            q.tail(q_joint.size()) = q_joint;

            return q;
        }

        [[nodiscard]] VectorX velocity() const {
            VectorX u(6 + dq_joint.size());
            u.segment<3>(0) = v_WB;
            u.segment<3>(3) = omega_B;
            u.tail(dq_joint.size()) = dq_joint;

            return u;
        }
    };

    struct RawSensors {
        Timestamp stamp{};

        Vector3 imu_accel_B{Vector3::Zero()};
        Vector3 imu_gyro_B{Vector3::Zero()};
        Quaternion imu_attitude_WB{Quaternion::Identity()};

        VectorX q_joint{};
        VectorX dq_joint{};
        VectorX tau_motor_est{};
    };

    struct EstimatedState {
        Timestamp stamp{};

        Vector3 p_WB{Vector3::Zero()};
        Quaternion q_WB{Quaternion::Identity()};
        Vector3 v_WB{Vector3::Zero()};
        Vector3 omega_B{Vector3::Zero()};

        VectorX q_joint{};
        VectorX dq_joint{};

        Vector3 p_body_from_wheel_W{Vector3::Zero()};
        Vector3 v_body_from_wheel_W{Vector3::Zero()};

        std::array<Vector3, kLegCount> p_wheel_endpoint_W{};
        std::array<double, kLegCount> contact_probability{};
        std::array<bool, kLegCount> contact_estimated{};

        MatrixX covariance{};

        EstimatedState() {
            for (Vector3& endpoint : p_wheel_endpoint_W) {
                endpoint.setZero();
            }
        }
    };

    struct StateSnapshot {
        Timestamp stamp{};
        GeneralizedState state{};

        std::array<double, kLegCount> contact_probability{};
        std::array<bool, kLegCount> contact_estimated{};

        Plane terrain{};
    };

}  // namespace wql