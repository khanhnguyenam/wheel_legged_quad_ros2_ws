#include "legged_controllers/gait/HybridLocomotion.hpp"
#include "legged_controllers/JointStateSnapshot.h"
#include "legged_interface/PinocchioRobotModel.hpp"
#include "legged_interface/msg/wbc_output.hpp"
#include "legged_interface/msg/contact_probabilities.hpp"
#include "legged_wbc/WholeBodyController.hpp"
#include <legged_estimation/GroundTruthOdometry.h>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include "legged_interface/TerrainPlane.hpp"
#include <nav_msgs/msg/odometry.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include <functional>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <numbers>
#include <stdexcept>

namespace {
using namespace wql;
using Joint = sensor_msgs::msg::JointState;
using Odom = nav_msgs::msg::Odometry;
using Contact = legged_interface::msg::ContactProbabilities;
using Output = legged_interface::msg::WbcOutput;
using Clock = std::chrono::steady_clock;


std::int64_t ns(const builtin_interfaces::msg::Time& t)
{
    return t.sec < 0 || t.nanosec >= 1'000'000'000U ? -1
        : static_cast<std::int64_t>(t.sec) * 1'000'000'000LL + t.nanosec;
}

geometry_msgs::msg::Vector3 rosVector(const Vector3& v)
{
    geometry_msgs::msg::Vector3 out;
    out.x = v.x();
    out.y = v.y();
    out.z = v.z();
    return out;
}

class WheelLeggedController final : public rclcpp::Node {
public:
    explicit WheelLeggedController(const rclcpp::NodeOptions& options,
                                   std::function<void(const Joint&)> command_sink,
                                   std::shared_ptr<legged::JointStateSnapshot> joint_snapshot)
        : Node("wheel_legged_wbc", options), joint_snapshot_(std::move(joint_snapshot)),
          command_sink_(std::move(command_sink))
    {
        rcl_interfaces::msg::ParameterDescriptor startup_only;
        startup_only.read_only = true;
        WheelLeggedModelNames model_names;
        const auto names = declare_parameter<std::vector<std::string>>(
            "robot.joint_names", {model_names.joints.begin(), model_names.joints.end()}, startup_only);
        const auto frames = declare_parameter<std::vector<std::string>>(
            "robot.wheel_frames", {model_names.wheel_frames.begin(), model_names.wheel_frames.end()}, startup_only);
        const auto hip_positions = declare_parameter<std::vector<double>>(
            "robot.hip_positions_m", {0.3285, -0.072, 0.0, 0.3285, 0.072, 0.0,
                                      -0.3285, -0.072, 0.0, -0.3285, 0.072, 0.0}, startup_only);
        const auto geometry_values = declare_parameter<std::vector<double>>(
            "robot.geometry_m", {0.11973, 0.35, 0.35, 0.0, 0.0, 0.11}, startup_only);
        const auto radii = declare_parameter<std::vector<double>>(
            "robot.wheel_radius_m", {0.11371, 0.11402, 0.11371, 0.11402}, startup_only);
        const auto offsets = declare_parameter<std::vector<double>>(
            "robot.tread_offset_m", {-0.04262, 0.04319, -0.04262, 0.04319}, startup_only);
        if (names.size() != model_names.joints.size() || frames.size() != kLegCount ||
            hip_positions.size() != 3 * kLegCount || geometry_values.size() != 6 ||
            radii.size() != kLegCount || offsets.size() != kLegCount) {
            throw std::invalid_argument("Invalid wheel-legged robot configuration dimensions.");
        }
        std::copy(names.begin(), names.end(), model_names.joints.begin());
        std::copy(frames.begin(), frames.end(), model_names.wheel_frames.begin());
        joint_names_ = model_names.joints;
        WheelModelParameters geometry;
        geometry.geometry = {geometry_values[0], geometry_values[1], geometry_values[2],
                             geometry_values[3], geometry_values[4], geometry_values[5]};
        for (std::size_t i = 0; i < kLegCount; ++i) {
            geometry.hip_B[i] = {hip_positions[3 * i], hip_positions[3 * i + 1], hip_positions[3 * i + 2]};
        }
        auto path = declare_parameter("robot.urdf_path", std::string{}, startup_only);
        if (path.empty()) {
            path = ament_index_cpp::get_package_share_directory("b2w_description") + "/urdf/b2w_description.urdf";
        }
        model_ = std::make_unique<PinocchioRobotModel>(path, geometry, NumericalTolerances{}, model_names);
        WbcParameters params;
        const auto& limits = model_->jointLimits();
        params.joint_limits.assign(limits.begin(), limits.end());
        params.torque_limits_nm.resize(limits.size());
        for (Eigen::Index i = 0; i < params.torque_limits_nm.size(); ++i) {
            params.torque_limits_nm(i) = limits[i].torque_nm;
        }
        params.friction = declare_parameter("friction", 0.5);
        friction_ = params.friction;
        declare_parameter("controller_enabled", true);
        declare_parameter("motion_enabled", true);
        std::copy(radii.begin(), radii.end(), params.wheel_radius_m.begin());
        std::copy(offsets.begin(), offsets.end(), params.tread_offset_m.begin());
        wbc_ = std::make_unique<WholeBodyController>(params, solver_);
        wheel_radius_ = params.wheel_radius_m;
        tread_offset_ = params.tread_offset_m;
        yaw_rate_limit_ = declare_parameter("yaw_rate_limit", 0.30, startup_only);
        if (!std::isfinite(yaw_rate_limit_) || yaw_rate_limit_ <= 0.0) {
            throw std::invalid_argument("Invalid B2W yaw rate limit.");
        }
        if (declare_parameter("hybrid", false, startup_only)) {
            const auto gait = declare_parameter("gait", std::string("hybrid_crawl"));
            if (!parseGait(gait)) {
                throw std::invalid_argument("Unknown B2W gait. See the supported presets in b2w_pipeline.launch.py.");
            }
            LocomotionParameters planning;
            planning.drive_speed_limit = declare_parameter("drive_speed_limit", planning.drive_speed_limit, startup_only);
            planning.drive_yaw_rate_limit = declare_parameter("drive_yaw_rate_limit", planning.drive_yaw_rate_limit, startup_only);
            planning.trot_speed_limit = declare_parameter("trot_speed_limit", planning.trot_speed_limit, startup_only);
            planning.trot_reverse_speed_limit = declare_parameter(
                "trot_reverse_speed_limit", planning.trot_reverse_speed_limit, startup_only);
            planning.yaw_rate_limit = yaw_rate_limit_;
            planning.swing_yaw_rate_limit = declare_parameter(
                "swing_yaw_rate_limit", planning.swing_yaw_rate_limit, startup_only);
            planning.pair_yaw_rate_limit = declare_parameter(
                "pair_yaw_rate_limit", planning.pair_yaw_rate_limit, startup_only);
            planning.roll_speed_limit = declare_parameter("roll_speed_limit", planning.roll_speed_limit, startup_only);
            planning.swing_roll_limit = declare_parameter("swing_roll_limit", planning.swing_roll_limit, startup_only);
            planning.touchdown_step_m = declare_parameter("touchdown_step_m", planning.touchdown_step_m, startup_only);
            planning.swing_height_m = declare_parameter("swing_height_m", planning.swing_height_m, startup_only);
            planning.min_swing_height_m = declare_parameter("min_swing_height_m", planning.min_swing_height_m, startup_only);
            planning.support_margin_m = declare_parameter("support_margin_m", planning.support_margin_m, startup_only);
            planning.shift_margin_m = declare_parameter("shift_margin_m", planning.shift_margin_m, startup_only);
            planning.wheel_legged_trot_transfer_s = declare_parameter("wheel_legged.trot_transfer_s", planning.wheel_legged_trot_transfer_s, startup_only);
            planning.wheel_legged_trot_swing_s = declare_parameter("wheel_legged.trot_swing_s", planning.wheel_legged_trot_swing_s, startup_only);
            planning.wheel_legged_preview_s = declare_parameter("wheel_legged.preview_s", planning.wheel_legged_preview_s, startup_only);
            planning.wheel_legged_wheel_speed_limit_mps = declare_parameter("wheel_legged.wheel_speed_limit_mps", planning.wheel_legged_wheel_speed_limit_mps, startup_only);
            auto& wheel = planning.wheel_cost;
            wheel.rolling_acceleration = declare_parameter("cost.wheel.rolling_acceleration", wheel.rolling_acceleration, startup_only);
            wheel.rolling_velocity = declare_parameter("cost.wheel.rolling_velocity", wheel.rolling_velocity, startup_only);
            wheel.rolling_travel = declare_parameter("cost.wheel.rolling_travel", wheel.rolling_travel, startup_only);
            wheel.swing_acceleration = declare_parameter("cost.wheel.swing_acceleration", wheel.swing_acceleration, startup_only);
            wheel.touchdown_longitudinal = declare_parameter("cost.wheel.touchdown_longitudinal", wheel.touchdown_longitudinal, startup_only);
            wheel.touchdown_lateral = declare_parameter("cost.wheel.touchdown_lateral", wheel.touchdown_lateral, startup_only);
            wheel.swing_clearance = declare_parameter("cost.wheel.swing_clearance", wheel.swing_clearance, startup_only);
            auto& base = planning.base_cost;
            base.acceleration = declare_parameter("cost.base.acceleration", base.acceleration, startup_only);
            base.velocity = declare_parameter("cost.base.velocity", base.velocity, startup_only);
            base.displacement = declare_parameter("cost.base.displacement", base.displacement, startup_only);
            const double brake_preview = declare_parameter("wheel_legged.brake_footprint_preview", 0.0, startup_only);
            if (!std::isfinite(brake_preview) || brake_preview < 0.0 || brake_preview > 1.0) {
                throw std::invalid_argument("wheel_legged.brake_footprint_preview must be in [0, 1].");
            }
            hybrid_ = std::make_unique<HybridLocomotion>(solver_, planning, brake_preview);
            forward_input_limit_ = std::max({forward_input_limit_, planning.drive_speed_limit, planning.roll_speed_limit});
            yaw_rate_limit_ = std::max(yaw_rate_limit_, planning.drive_yaw_rate_limit);
        }
        control_parameters_callback_ = add_on_set_parameters_callback(
            [this](const std::vector<rclcpp::Parameter>& params) {
                rcl_interfaces::msg::SetParametersResult result;
                result.successful = true;
                bool reset_command = false;
                for (const auto& param : params) {
                    if (param.get_name() == "gait" && (param.get_type() != rclcpp::ParameterType::PARAMETER_STRING
                        || !parseGait(param.as_string()))) {
                        result.successful = false;
                        result.reason = "Unknown B2W gait. See the supported presets in b2w_pipeline.launch.py.";
                        return result;
                    }
                    if (param.get_name() == "motion_enabled") {
                        if (param.get_type() != rclcpp::ParameterType::PARAMETER_BOOL) {
                            result.successful = false;
                            result.reason = "motion_enabled must be a Boolean.";
                            return result;
                        }
                        reset_command = true;
                    }
                }
                if (reset_command) {
                    last_reference_ = {};
                }
                return result;
            });
        const auto qos = rclcpp::SensorDataQoS();
        if (joint_snapshot_) {
            joints_ = std::make_shared<Joint>();
            joints_->name = joint_snapshot_->names();
            joints_->position.resize(joint_names_.size());
            joints_->velocity.resize(joint_names_.size());
        } else {
            joints_sub_ = create_subscription<Joint>("/joint_states", qos, [this](Joint::SharedPtr msg) {
                joints_ = std::move(msg);
            });
        }
        ground_truth_ = std::make_unique<legged::GroundTruthOdometry>(
            *this, "/state/odometry", qos, legged::GroundTruthTwistConvention::BodyVelocity);
        contact_sub_ = create_subscription<Contact>("/contact_probabilities", qos,
            [this](Contact::SharedPtr msg) { contacts_ = std::move(msg); });
        terrain_sub_ = create_subscription<geometry_msgs::msg::PoseArray>("/terrain/contact_points", qos,
            [this](geometry_msgs::msg::PoseArray::SharedPtr msg) { terrain_contacts_ = std::move(msg); });
        const auto update_reference = [this](const geometry_msgs::msg::Twist& msg) {
            if (!get_parameter("motion_enabled").as_bool()) {
                return;
            }
            const PlanarCommand reference{msg.linear.x, msg.angular.z, msg.linear.y};
            if (!reference.isFinite()) {
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1500, "Ignoring nonfinite velocity command.");
                return;
            }
            const auto gait = hybrid_ ? parseGait(get_parameter("gait").as_string()) : std::nullopt;
            const double lateral_limit = gait && std::abs(reference.forward_mps) < .012
                && (*gait == GaitPattern::Trot || *gait == GaitPattern::WheelLeggedTrot) ? .20 : .04;
            reference_velocity_B_ = {std::clamp(reference.forward_mps, -forward_input_limit_, forward_input_limit_),
                                     std::clamp(reference.lateral_mps, -lateral_limit, lateral_limit), 0.0};
            reference_yaw_rate_ = std::clamp(reference.yaw_rad_s, -yaw_rate_limit_, yaw_rate_limit_);
            last_reference_ = Clock::now();
        };
        reference_sub_ = create_subscription<geometry_msgs::msg::Twist>("/wbc/reference", 1, update_reference);
        cmd_vel_sub_ = create_subscription<geometry_msgs::msg::Twist>("/cmd_vel", 1, update_reference);
        if (!command_sink_) torque_pub_ = create_publisher<Joint>("/joint_command", qos);
        status_pub_ = create_publisher<Output>("/wbc/output", qos);
        timer_ = create_wall_timer(std::chrono::milliseconds(5), [this] { update(); });
    }

private:
    bool buildState(GeneralizedState& state, const legged::GroundTruthSample& sample) const
    {
        if (odom_->header.frame_id != "world"
            || joints_->name.size() != joint_names_.size()
            || joints_->position.size() != joint_names_.size()
            || joints_->velocity.size() != joint_names_.size()) {
            return false;
        }
        state.q_joint.resize(16);
        state.dq_joint.resize(16);
        for (std::size_t i = 0; i < joint_names_.size(); ++i) {
            const auto found = std::find(joints_->name.begin(), joints_->name.end(), joint_names_[i]);
            if (found == joints_->name.end()) {
                return false;
            }
            const auto index = std::distance(joints_->name.begin(), found);
            state.q_joint(i) = joints_->position[index];
            state.dq_joint(i) = joints_->velocity[index];
        }
        if (!sample.valid) return false;
        const auto& base = sample.world;
        state.p_WB = base.positionWorld;
        state.q_WB = base.orientationWorldFromBody;
        state.v_WB = base.linearVelocityWorld;
        state.omega_B = state.q_WB.conjugate() * base.angularVelocityWorld;
        return static_cast<bool>(validate(state, NumericalTolerances{}));
    }

    void update()
    {
        if (joint_snapshot_) {
            legged::JointStateSnapshot::Sample sample;
            if (!joint_snapshot_->read(sample)) return;
            joints_->header.stamp = rclcpp::Time(sample.stamp_ns, RCL_ROS_TIME);
            std::copy(sample.position.begin(), sample.position.end(), joints_->position.begin());
            std::copy(sample.velocity.begin(), sample.velocity.end(), joints_->velocity.begin());
        }
        legged::GroundTruthSample ground_truth;
        if (!ground_truth_->readWorld(ground_truth)) return;
        odom_ = ground_truth.raw;
        if (!joints_ || !odom_ || !contacts_) {
            return;
        }
        const auto stamp = ns(joints_->header.stamp);
        const auto odom_stamp = ns(odom_->header.stamp);
        if (stamp < 0 || odom_stamp < 0 || stamp == last_stamp_
            || std::abs(stamp - odom_stamp) > 12'000'000) {
            return;
        }
        if (stamp < last_stamp_) {
            reset();
        }
        const double dt = std::clamp((stamp - last_stamp_) * 1e-9, 0.0, 0.02);
        last_stamp_ = stamp;
        Output output;
        output.header.stamp = joints_->header.stamp;
        output.header.frame_id = "world";
        output.hybrid_enabled = static_cast<bool>(hybrid_);
        output.planned_support = planned_support_;
        const auto contact_stamp = ns(contacts_->header.stamp);
        const bool fresh = contact_stamp >= 0 && std::abs(stamp - contact_stamp) <= 50'000'000;
        for (std::size_t i = 0; i < kLegCount; ++i) {
            const auto name = toString(static_cast<LegId>(i));
            const auto match = std::find(contacts_->leg_names.begin(), contacts_->leg_names.end(), name);
            output.observed_support[i] = fresh && match != contacts_->leg_names.end()
                && contacts_->probability[std::distance(contacts_->leg_names.begin(), match)] >= 0.5;
        }
        if (!get_parameter("controller_enabled").as_bool()) {
            reset();
            output.status_message = "WBC torque output disabled.";
            status_pub_->publish(output);
            return;
        }
        const bool all_support = std::all_of(
            output.observed_support.begin(), output.observed_support.end(), [](bool c) { return c; });
        bool has_required_support = true;
        for (std::size_t i = 0; i < kLegCount; ++i) {
            has_required_support &= !planned_support_[i] || output.observed_support[i];
        }
        if (has_required_support) {
            last_required_support_stamp_ = stamp;
        }
        if (stamp < 750'000'000 || (!active_ && !all_support)
            || (active_ && stamp - last_required_support_stamp_ > 80'000'000)) {
            reset();
            output.status_message = "Waiting for the required Gazebo wheel contacts.";
            status_pub_->publish(output);
            return;
        }

        GeneralizedState state;
        if (!buildState(state, ground_truth)) {
            output.status_message = "Invalid ground-truth state.";
            status_pub_->publish(output);
            return;
        }
        const auto evaluated = model_->evaluate(state);
        if (!evaluated) {
            output.status_message = evaluated.status.message;
            status_pub_->publish(output);
            return;
        }
        const auto& model = evaluated.data;
        if (!active_) {
            com_reference_ = model.com_position_W;
            posture_reference_ = state.q_joint;
            initial_attitude_ = state.q_WB;
            attitude_reference_ = state.q_WB;
            active_ = true;
        }

        const bool motion_enabled = get_parameter("motion_enabled").as_bool();
        if (!motion_enabled) {
            last_reference_ = {};
        }
        output.motion_enabled = motion_enabled;
        const bool fresh_command = motion_enabled
            && Clock::now() - last_reference_ < std::chrono::milliseconds(200);
        const Vector3 velocity_B = fresh_command ? reference_velocity_B_ : Vector3::Zero();
        const double yaw_rate = fresh_command ? reference_yaw_rate_ : 0.0;
        output.forward_command_mps = velocity_B.x();
        output.yaw_command_rad_s = yaw_rate;
        const Plane fallback_ground{Vector3::Zero(), Vector3::UnitZ(), true};
        const auto gait = hybrid_ ? parseGait(get_parameter("gait").as_string()) : std::nullopt;
        const bool wheel_legged = gait && (usesWheelLegged(*gait) || usesWheelLegged(hybrid_->pattern()));
        const Plane ground = wheel_legged ? wheel_leggedTerrain(stamp, fallback_ground) : fallback_ground;
        WbcReference reference;
        reference.planned_support = output.planned_support;
        reference.joint_posture_acceleration = 35.0 * (posture_reference_ - state.q_joint)
            - 10.0 * state.dq_joint;
        for (std::size_t i = 0; i < kLegCount; ++i) {
            reference.joint_posture_acceleration(4 * i + 3) = 0.0;
        }

        if (hybrid_) {
            if (!applyHybrid(model, ground, stamp * 1e-9, {velocity_B.x(), yaw_rate, velocity_B.y()}, output, reference)) {
                status_pub_->publish(output);
                return;
            }
        } else {
            legacy_heading_rad_ += dt * yaw_rate;
            setAttitudeReference(state, {legacy_heading_rad_, yaw_rate, 0.0}, std::abs(yaw_rate) > 1e-6,
                                 output, reference);
            const Vector3 velocity_W = attitude_reference_ * velocity_B;
            com_reference_ += dt * velocity_W;
            reference.com_acceleration_W = 35.0 * (com_reference_ - model.com_position_W)
                + 12.0 * (velocity_W - model.com_velocity_W);
            const auto u = state.velocity();
            for (std::size_t i = 0; i < kLegCount; ++i) {
                const auto& wheel = model.wheel_center[i];
                const Vector3 radius = wheel.pose_W.position - model.com_position_W;
                const Vector3 target_W = velocity_W + yaw_rate * Vector3::UnitZ().cross(radius);
                reference.wheel_acceleration_W[i] = 9.0 * (target_W - wheel.J_W * u);
            }
        }
        const auto begin = Clock::now();
        const auto solved = wbc_->solve(model, ground, reference);
        output.solve_ms = std::chrono::duration<double, std::milli>(Clock::now() - begin).count();
        output.com_world = rosVector(model.com_position_W);
        output.reference_com_world = rosVector(com_reference_);
        output.valid = static_cast<bool>(solved.status);
        output.status_message = solved.status.message;
        if (solved.status) {
            std::copy_n(solved.udot.data(), 22, output.udot.begin());
            std::copy_n(solved.joint_udot.data(), 16, output.joint_udot.begin());
            std::copy_n(solved.torque.data(), 16, output.torque.begin());
            output.dynamics_residual = solved.dynamics_residual;
            output.rolling_residual = solved.rolling_residual;
            output.inequality_violation = solved.status.inequality_violation;
            output.tracking_residual = solved.level_residuals.front();
            for (std::size_t i = 0; i < kLegCount; ++i) {
                output.contact_force_world[i] = rosVector(solved.force_W[i]);
            }
            Joint command;
            command.header.stamp = joints_->header.stamp;
            command.name.assign(joint_names_.begin(), joint_names_.end());
            command.effort.assign(solved.torque.data(), solved.torque.data() + solved.torque.size());
            if (command_sink_) command_sink_(command);
            else torque_pub_->publish(command);
        }
        status_pub_->publish(output);
    }

    void reset()
    {
        active_ = false;
        centroidal_stamp_ = -1.0;
        last_reference_ = {};
        legacy_heading_rad_ = 0.0;
        skidding_ = false;
        wheel_legged_measurement_.reset();
        terrain_plane_ = {};
        terrain_stamp_ = -1;
        planned_support_.fill(true);
        if (hybrid_) {
            hybrid_->reset();
        }
    }

    void setAttitudeReference(const GeneralizedState& state, const HeadingSample& yaw,
                              bool turning, Output& output, WbcReference& wbc)
    {
        const Vector3 up_B = state.q_WB.conjugate() * Vector3::UnitZ();
        skidding_ = turning || (skidding_ && std::abs(up_B.dot(state.omega_B)) > .026);
        wbc.allow_lateral_slip = skidding_;
        if (skidding_) {
            wbc.minimum_normal_force_n = 20.0;
        }
        attitude_reference_ = Quaternion(Eigen::AngleAxisd(yaw.angle_rad, Vector3::UnitZ())) * initial_attitude_;
        const Quaternion error = state.q_WB.conjugate() * attitude_reference_;
        const Vector3 angle_error = (error.w() >= 0.0 ? 2.0 : -2.0) * error.vec();
        wbc.base_angular_acceleration_B = 35.0 * angle_error - 10.0 * state.omega_B;
        if (skidding_) {
            const double yaw_error = std::clamp(up_B.dot(angle_error), -.27, .27);
            const double correction = 78.0 * yaw_error + 16.0 * (yaw.rate_rad_s - up_B.dot(state.omega_B));
            wbc.base_angular_acceleration_B += up_B * (yaw.acceleration_rad_s2 + correction
                - up_B.dot(wbc.base_angular_acceleration_B));
        }
        const Vector3 forward = attitude_reference_ * Vector3::UnitX();
        output.yaw_reference_rad = std::atan2(forward.y(), forward.x());
        output.yaw_rate_reference_rad_s = yaw.rate_rad_s;
        output.lateral_slip_allowed = wbc.allow_lateral_slip;
    }

    bool applyHybrid(const RobotModelData& model, const Plane& ground, double now,
                     PlanarCommand command, Output& output, WbcReference& wbc)
    {
        LocomotionState state;
        state.com = {model.com_position_W, model.com_velocity_W};
        state.forward_W = attitude_reference_ * Vector3::UnitX();
        const Vector3 measured_forward = model.evaluated_state.q_WB * Vector3::UnitX();
        const Vector3 initial_forward = initial_attitude_ * Vector3::UnitX();
        state.measured_heading_rad = std::remainder(std::atan2(measured_forward.y(), measured_forward.x())
            - std::atan2(initial_forward.y(), initial_forward.x()), 2.0 * std::numbers::pi);
        state.base_tilt_rad = std::acos(std::clamp(
            (model.evaluated_state.q_WB * Vector3::UnitZ()).z(), -1.0, 1.0));
        const auto gait = parseGait(get_parameter("gait").as_string());
        const auto u = model.evaluated_state.velocity();
        std::array<WbcWheelGeometry, kLegCount> wheels;
        for (std::size_t i = 0; i < kLegCount; ++i) {
            wheels[i] = buildWbcWheelGeometry(model, ground, static_cast<LegId>(i),
                                              wheel_radius_[i], tread_offset_[i]);
            if (!wheels[i].frame) {
                output.status_message = wheels[i].frame.status.message;
                return false;
            }
            state.wheel_contact_W[i] = wheels[i].C0.pose_W.position;
            state.rolling_direction_W[i] = wheels[i].frame.R_WC.col(0);
            state.wheel_velocity_W[i] = wheels[i].C0.J_W * u;
            output.wheel_world[i] = rosVector(state.wheel_contact_W[i]);
        }
        if (usesWheelLegged(*gait) || usesWheelLegged(hybrid_->pattern())) {
            setWheelLeggedMeasurement(model, ground, now, state);
        }
        const auto reference = hybrid_->update(now, state, output.observed_support, command, *gait);
        output.gait_pattern = gaitName(reference.pattern);
        output.gait_phase = static_cast<std::uint8_t>(reference.phase);
        output.swing_leg = static_cast<std::uint8_t>(reference.swing_leg);
        output.plan_ms = reference.plan_ms;
        output.plan_inequality_violation = reference.plan_violation;
        if (!reference.plan_warning.empty()) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1200, "%s", reference.plan_warning.c_str());
        }
        if (!reference.fault.empty()) {
            output.status_message = reference.fault;
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1500, "%s", reference.fault.c_str());
            return false;
        }
        if (usesWheelLegged(reference.pattern)) {
            setWheelLeggedAttitude(model.evaluated_state, reference, ground, output, wbc);
        } else {
            setAttitudeReference(model.evaluated_state, reference.heading, reference.turn_in_progress, output, wbc);
        }
        if (reference.pattern == GaitPattern::Drive && wbc.allow_lateral_slip) {
            // Tire drag can shrink the footprint during a sustained skid.
            // Favor abduction posture while the rolling and support rows stay hard.
            wbc.joint_posture_weight_scale = VectorX::Ones(wbc.joint_posture_acceleration.size());
            for (std::size_t i = 0; i < kLegCount; ++i) {
                wbc.joint_posture_weight_scale(4 * i) = 10.0;
            }
        }
        output.planned_support = reference.support;
        wbc.planned_support = reference.support;
        const bool recover_contact = usesWheelLegged(reference.pattern) && reference.phase != GaitPhase::Swing
            && std::count(output.observed_support.begin(), output.observed_support.end(), true) == 3;
        if (recover_contact) {
            // While the gait waits for four-wheel support, the HQP uses the
            // three real contacts and lowers the bouncing wheel to the plane.
            wbc.planned_support = output.observed_support;
        }
        planned_support_ = wbc.planned_support;
        if (reference.phase == GaitPhase::Swing) {
            wbc.minimum_normal_force_n = 20.0;
            wbc.rolling_tracking_weight = 2.6;
        }
        if (reference.pattern == GaitPattern::StandingPace && reference.phase == GaitPhase::Shift) {
            wbc.com_tracking_weight = 2.2;
        }
        com_reference_ = reference.com.p;
        wbc.com_acceleration_W = reference.com.a
            + 40.0 * (reference.com.p - model.com_position_W)
            + 13.0 * (reference.com.v - model.com_velocity_W);
        if (reference.centroidal && (reference.phase == GaitPhase::Swing
            || (reference.phase == GaitPhase::Touchdown
                && (reference.pattern == GaitPattern::StandingPace || reference.recover_turn_contacts)))) {
            if (!updateCentroidal(model, state, now, output, wbc)) {
                return false;
            }
        } else {
            centroidal_stamp_ = -1.0;
        }
        for (std::size_t i = 0; i < kLegCount; ++i) {
            auto desired = reference.wheels[i];
            if (recover_contact && !wbc.planned_support[i]) {
                const auto& normal = ground.normal_W;
                const double distance = normal.dot(state.wheel_contact_W[i] - ground.point_W);
                desired.p = state.wheel_contact_W[i] - (distance + .008) * normal;
                desired.v = state.wheel_velocity_W[i] - (normal.dot(state.wheel_velocity_W[i]) + .025) * normal;
                desired.a.setZero();
            }
            output.reference_wheel_world[i] = rosVector(desired.p);
            const double kp = wbc.planned_support[i] ? 24.0 : 135.0;
            const double kd = wbc.planned_support[i] ? 11.0 : 21.0;
            wbc.wheel_acceleration_W[i] = desired.a + kp * (desired.p - state.wheel_contact_W[i])
                + kd * (desired.v - state.wheel_velocity_W[i]);
            wbc.swing_spin_acceleration[i] = -10.0 * model.evaluated_state.dq_joint(4 * i + 3);
            if (usesWheelLegged(reference.pattern) && !wbc.planned_support[i]) {
                const Vector3 tangent = state.rolling_direction_W[i];
                const double drive_map = tangent.dot(wheels[i].C.J_W.col(6 + 4 * i + 3));
                if (std::abs(drive_map) > .05) {
                    const double spin = std::clamp(-tangent.dot(desired.v) / drive_map, -4.8, 4.8);
                    wbc.swing_spin_acceleration[i] = 16.0 * (spin - model.evaluated_state.dq_joint(4 * i + 3));
                }
            }
        }
        return true;
    }

    void setWheelLeggedMeasurement(const RobotModelData& model, const Plane& ground, double now, LocomotionState& state)
    {
        const auto& measured = model.evaluated_state;
        const Matrix3 rotation = measured.q_WB.toRotationMatrix();
        const double roll = std::atan2(rotation(2, 1), rotation(2, 2));
        const double pitch = std::atan2(-rotation(2, 0), rotation.col(0).head<2>().norm());
        const double yaw = std::atan2(rotation(1, 0), rotation(0, 0));
        const double lateral_omega = std::sin(roll) * measured.omega_B.y() + std::cos(roll) * measured.omega_B.z();
        state.base_angles.p = {roll, pitch, yaw};
        state.base_angles.v = {measured.omega_B.x() + std::tan(pitch) * lateral_omega,
            std::cos(roll) * measured.omega_B.y() - std::sin(roll) * measured.omega_B.z(),
            lateral_omega / std::max(.15, std::cos(pitch))};
        state.terrain = ground;
        const auto& normal = ground.normal_W;
        state.ground_z = ground.point_W.z() - normal.head<2>().dot(
            state.com.p.head<2>() - ground.point_W.head<2>()) / normal.z();
        state.mass_kg = model.M(0, 0);
        const Matrix3 first_moment = model.M.block<3, 3>(0, 3);
        state.inertia_B = model.M.block<3, 3>(3, 3) - first_moment.transpose() * first_moment / state.mass_kg;
        const double dt = now - wheel_legged_measurement_stamp_;
        if (wheel_legged_measurement_ && dt > 0.0 && dt < .06) {
            const auto acceleration = [dt](const Vector3& speed, const Vector3& previous_speed, const Vector3& previous_accel,
                                          double limit) -> Vector3 {
                return (.30 / dt * (speed - previous_speed) + .70 * previous_accel)
                    .cwiseMax(Vector3::Constant(-limit)).cwiseMin(Vector3::Constant(limit));
            };
            const auto& previous = *wheel_legged_measurement_;
            state.com.a = acceleration(state.com.v, previous.com.v, previous.com.a, 1.8);
            state.base_angles.a = acceleration(state.base_angles.v, previous.base_angles.v, previous.base_angles.a, 3.0);
            for (std::size_t i = 0; i < kLegCount; ++i) {
                state.wheel_acceleration_W[i] = acceleration(state.wheel_velocity_W[i], previous.wheel_velocity_W[i],
                                                            previous.wheel_acceleration_W[i], 4.0);
            }
        }
        wheel_legged_measurement_ = state;
        wheel_legged_measurement_stamp_ = now;
    }

    Plane wheel_leggedTerrain(std::int64_t stamp, const Plane& fallback)
    {
        if (terrain_contacts_ && terrain_contacts_->header.frame_id == "world") {
            const auto terrain_time = ns(terrain_contacts_->header.stamp);
            if (terrain_time > terrain_stamp_ && std::abs(stamp - terrain_time) < 70'000'000) {
                terrain_stamp_ = terrain_time;
                std::vector<Vector3> points;
                for (const auto& pose : terrain_contacts_->poses) {
                    points.emplace_back(pose.position.x, pose.position.y, pose.position.z);
                }
                const auto fit = fitTerrainPlane(points);
                if (fit && fit.plane.normal_W.z() > .80) {
                    if (terrain_plane_.valid) {
                        terrain_plane_.point_W = .86 * terrain_plane_.point_W + .14 * fit.plane.point_W;
                        terrain_plane_.normal_W = (.86 * terrain_plane_.normal_W + .14 * fit.plane.normal_W).normalized();
                    } else {
                        terrain_plane_ = fit.plane;
                    }
                }
            }
        }
        return terrain_plane_.valid ? terrain_plane_ : fallback;
    }

    void setWheelLeggedAttitude(const GeneralizedState& state, const HybridReference& reference, const Plane& ground,
                         Output& output, WbcReference& wbc)
    {
        const Vector3 initial_forward = initial_attitude_ * Vector3::UnitX();
        const double initial_yaw = std::atan2(initial_forward.y(), initial_forward.x());
        TrajectoryPoint angles = reference.attitude_rpy.value_or(TrajectoryPoint{
            Vector3(0., 0., reference.heading.angle_rad), Vector3(0., 0., reference.heading.rate_rad_s),
            Vector3(0., 0., reference.heading.acceleration_rad_s2)});
        angles.p.z() += initial_yaw;
        if (!reference.attitude_rpy) {
            angles.p.head<2>() = terrainTilt(ground.normal_W, angles.p.z()).head<2>();
        }
        attitude_reference_ = Eigen::AngleAxisd(angles.p.z(), Vector3::UnitZ())
            * Eigen::AngleAxisd(angles.p.y(), Vector3::UnitY()) * Eigen::AngleAxisd(angles.p.x(), Vector3::UnitX());
        const Quaternion error = state.q_WB.conjugate() * attitude_reference_;
        const Vector3 angle_error = (error.w() >= 0.0 ? 2.0 : -2.0) * error.vec();
        const auto [omega_W, alpha_W] = worldAngularMotion(angles);
        wbc.base_angular_acceleration_B = state.q_WB.conjugate() * alpha_W
            + 45.0 * angle_error + 13.0 * (state.q_WB.conjugate() * omega_W - state.omega_B);
        skidding_ = false;
        output.yaw_reference_rad = std::remainder(angles.p.z(), 2.0 * std::numbers::pi);
        output.yaw_rate_reference_rad_s = angles.v.z();
    }

    bool updateCentroidal(const RobotModelData& model, const LocomotionState& state,
                          double now, Output& output, WbcReference& wbc)
    {
        if (centroidal_stamp_ < 0.0 || centroidal_support_ != wbc.planned_support
            || now - centroidal_stamp_ >= .039) {
            const auto& measured = model.evaluated_state;
            const Matrix3 rotation = measured.q_WB.toRotationMatrix();
            const Quaternion attitude = attitude_reference_.conjugate() * measured.q_WB;
            const double sign = attitude.w() < 0.0 ? -1.0 : 1.0;
            const double mass = model.M(0, 0);
            const Matrix3 first_moment = model.M.block<3, 3>(0, 3);
            const Matrix3 inertia_B = model.M.block<3, 3>(3, 3) - first_moment.transpose() * first_moment / mass;
            const CentroidalState initial{state.com.p, state.com.v,
                2.0 * sign * (attitude_reference_ * attitude.vec()), rotation * measured.omega_B,
                rotation * inertia_B * rotation.transpose(), mass};
            const auto horizon = hybrid_->centroidalHorizon(now, state);
            const auto plan = solveCentroidalMpc(solver_, initial, horizon, friction_);
            if (!plan.status) {
                output.status_message = "Centroidal MPC: " + plan.status.message;
                return false;
            }
            centroidal_prediction_ = plan.knots.front();
            centroidal_stamp_ = now;
            centroidal_support_ = wbc.planned_support;
        }
        // Preserve fast local velocity feedback between force-plan updates.
        wbc.com_acceleration_W = centroidal_prediction_.com.a + 0.20 * wbc.com_acceleration_W;
        wbc.base_angular_acceleration_B = model.evaluated_state.q_WB.conjugate()
            * centroidal_prediction_.angular_acceleration_W + 0.25 * wbc.base_angular_acceleration_B;
        return true;
    }

    QpOasesSolver solver_;
    double friction_{0.5};
    double centroidal_stamp_{-1.0};
    SupportMask centroidal_support_{};
    CentroidalPrediction centroidal_prediction_;
    std::unique_ptr<PinocchioRobotModel> model_;
    std::unique_ptr<WholeBodyController> wbc_;
    std::unique_ptr<HybridLocomotion> hybrid_;
    std::array<std::string, 16> joint_names_{};
    std::array<double, kLegCount> wheel_radius_{};
    std::array<double, kLegCount> tread_offset_{};
    SupportMask planned_support_{true, true, true, true};
    std::shared_ptr<legged::JointStateSnapshot> joint_snapshot_;
    Joint::SharedPtr joints_;
    Odom::SharedPtr odom_;
    Contact::SharedPtr contacts_;
    rclcpp::Subscription<Joint>::SharedPtr joints_sub_;
    std::unique_ptr<legged::GroundTruthOdometry> ground_truth_;
    rclcpp::Subscription<Contact>::SharedPtr contact_sub_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr reference_sub_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseArray>::SharedPtr terrain_sub_;
    geometry_msgs::msg::PoseArray::SharedPtr terrain_contacts_;
    Plane terrain_plane_;
    std::int64_t terrain_stamp_{-1};
    std::function<void(const Joint&)> command_sink_;
    rclcpp::Publisher<Joint>::SharedPtr torque_pub_;
    rclcpp::Publisher<Output>::SharedPtr status_pub_;
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr control_parameters_callback_;
    bool active_{};
    std::int64_t last_stamp_{-1};
    double yaw_rate_limit_{.30};
    double forward_input_limit_{.12};
    double reference_yaw_rate_{};
    std::optional<LocomotionState> wheel_legged_measurement_;
    double wheel_legged_measurement_stamp_{};
    double legacy_heading_rad_{};
    bool skidding_{};
    std::int64_t last_required_support_stamp_{};
    Clock::time_point last_reference_{};
    Vector3 reference_velocity_B_{Vector3::Zero()};
    Vector3 com_reference_{Vector3::Zero()};
    VectorX posture_reference_;
    Quaternion initial_attitude_{Quaternion::Identity()};
    Quaternion attitude_reference_{Quaternion::Identity()};
};
}  // namespace

namespace legged {
rclcpp::Node::SharedPtr makeWheelLeggedWbcNode(const rclcpp::NodeOptions& options,
                                               std::function<void(const sensor_msgs::msg::JointState&)> sink,
                                               std::shared_ptr<JointStateSnapshot> snapshot)
{
    return std::make_shared<WheelLeggedController>(options, std::move(sink), std::move(snapshot));
}
}  // namespace legged

#ifndef LEGGED_WBC_COMPONENT
int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(legged::makeWheelLeggedWbcNode(rclcpp::NodeOptions{}, {}, {}));
    rclcpp::shutdown();
    return 0;
}
#endif
