#include "legged_interface/PinocchioRobotModel.hpp"
#include "legged_interface/JointModelMapping.hpp"
#include "legged_interface/SyntheticRobotModel.hpp"

#include <gtest/gtest.h>

#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/multibody/joint/joint-free-flyer.hpp>
#include <pinocchio/parsers/urdf.hpp>

#include <Eigen/Geometry>

#include <array>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <unistd.h>

namespace {

constexpr std::array<const char*, 16> joints{
    "FR_hip_joint", "FR_thigh_joint", "FR_calf_joint", "FR_foot_joint",
    "FL_hip_joint", "FL_thigh_joint", "FL_calf_joint", "FL_foot_joint",
    "RR_hip_joint", "RR_thigh_joint", "RR_calf_joint", "RR_foot_joint",
    "RL_hip_joint", "RL_thigh_joint", "RL_calf_joint", "RL_foot_joint"};

wql::GeneralizedState sampleState()
{
    wql::GeneralizedState state;
    state.p_WB = {0.13, -0.21, 0.65};
    state.q_WB = Eigen::Quaterniond{
        Eigen::AngleAxisd(0.31, wql::Vector3{0.2, 0.4, 0.9}.normalized())};
    state.q_joint = wql::VectorX::Zero(16);
    state.dq_joint = wql::VectorX::Zero(16);
    for (Eigen::Index i = 0; i < 16; ++i) {
        state.q_joint(i) = 0.03 * static_cast<double>(i - 7);
        state.dq_joint(i) = 0.04 * std::sin(static_cast<double>(i + 1));
    }
    state.v_WB = {0.31, -0.12, 0.08};
    state.omega_B = {0.14, -0.09, 0.21};
    return state;
}

wql::GeneralizedState shifted(const wql::GeneralizedState& initial, double dt)
{
    auto state = initial;
    state.p_WB += dt * initial.v_WB;
    state.q_WB = initial.q_WB * Eigen::Quaterniond{
        Eigen::AngleAxisd(initial.omega_B.norm() * dt,
                          initial.omega_B.normalized())};
    state.q_joint += dt * initial.dq_joint;
    return state;
}

TEST(PinocchioRobotModelTest, ValidatesAndMatchesFiniteDifferences)
{
    wql::PinocchioRobotModel model(
        B2W_TEST_URDF, wql::SyntheticRobotModel::exampleParameters());
    const auto state = sampleState();
    const auto nominal = model.evaluate(state);
    ASSERT_TRUE(nominal) << nominal.status.message;
    EXPECT_EQ(nominal.data.M.rows(), 22);
    EXPECT_GT(Eigen::SelfAdjointEigenSolver<wql::MatrixX>(nominal.data.M)
                  .eigenvalues().minCoeff(), 0.0);

    constexpr double eps = 1e-6;
    for (Eigen::Index j = 0; j < 16; ++j) {
        auto positive = state;
        auto negative = state;
        positive.q_joint(j) += eps;
        negative.q_joint(j) -= eps;
        const auto plus = model.evaluate(positive);
        const auto minus = model.evaluate(negative);
        ASSERT_TRUE(plus) << plus.status.message;
        ASSERT_TRUE(minus) << minus.status.message;
        for (std::size_t leg = 0; leg < 4; ++leg) {
            const auto derivative =
                (plus.data.wheel_center[leg].pose_W.position
                 - minus.data.wheel_center[leg].pose_W.position) / (2.0 * eps);
            EXPECT_NEAR((derivative - nominal.data.wheel_center[leg].J_W.col(6 + j)).norm(),
                        0.0, 2e-6) << "joint=" << j << " leg=" << leg;
        }
    }

    const auto plus = model.evaluate(shifted(state, eps));
    const auto minus = model.evaluate(shifted(state, -eps));
    ASSERT_TRUE(plus) << plus.status.message;
    ASSERT_TRUE(minus) << minus.status.message;
    const auto u = state.velocity();
    for (std::size_t leg = 0; leg < 4; ++leg) {
        const auto jdot_u =
            ((plus.data.wheel_center[leg].J_W
              - minus.data.wheel_center[leg].J_W) / (2.0 * eps)) * u;
        EXPECT_NEAR((jdot_u - nominal.data.wheel_center[leg].Jdot_u_W).norm(),
                    0.0, 3e-6) << "leg=" << leg;
        for (const auto member : {&wql::RobotModelData::leg_fixed_frame,
                                  &wql::RobotModelData::wheel_fixed_frame}) {
            const auto angular_jdot_u =
                (((plus.data.*member)[leg].J_omega_W
                  - (minus.data.*member)[leg].J_omega_W) / (2.0 * eps)) * u;
            EXPECT_NEAR((angular_jdot_u
                         - (nominal.data.*member)[leg].Jdot_u_omega_W).norm(),
                        0.0, 3e-6) << "leg=" << leg;
        }
    }
    const auto com_jdot_u =
        ((plus.data.J_com_W - minus.data.J_com_W) / (2.0 * eps)) * u;
    EXPECT_NEAR((com_jdot_u - nominal.data.Jdot_u_com_W).norm(), 0.0, 3e-6);
}

TEST(PinocchioRobotModelTest, MassAndBiasMatchIndependentRnea)
{
    wql::PinocchioRobotModel model(
        B2W_TEST_URDF, wql::SyntheticRobotModel::exampleParameters());
    const auto state = sampleState();
    const auto evaluated = model.evaluate(state);
    ASSERT_TRUE(evaluated) << evaluated.status.message;

    pinocchio::Model pin_model;
    pinocchio::urdf::buildModel(
        B2W_TEST_URDF, pinocchio::JointModelFreeFlyer(), pin_model);
    pinocchio::Data pin_data(pin_model);
    auto q = pinocchio::neutral(pin_model);
    q.head<3>() = state.p_WB;
    q.segment<4>(3) << state.q_WB.x(), state.q_WB.y(),
                       state.q_WB.z(), state.q_WB.w();
    wql::MatrixX T = wql::MatrixX::Zero(22, 22);
    const wql::Matrix3 R_BW = state.q_WB.toRotationMatrix().transpose();
    T.block<3, 3>(0, 0) = R_BW;
    T.block<3, 3>(3, 3).setIdentity();
    for (std::size_t i = 0; i < joints.size(); ++i) {
        const auto id = pin_model.getJointId(joints[i]);
        const auto iq = pin_model.idx_qs[id];
        if (pin_model.nqs[id] == 1) {
            q(iq) = state.q_joint(i);
        } else {
            q.segment<2>(iq) << std::cos(state.q_joint(i)),
                                    std::sin(state.q_joint(i));
        }
        T(pin_model.idx_vs[id], 6 + i) = 1.0;
    }
    const wql::VectorX v = T * state.velocity();
    wql::VectorX udot = wql::VectorX::LinSpaced(22, -0.25, 0.28);
    wql::VectorX a = T * udot;
    a.head<3>() -= state.omega_B.cross(R_BW * state.v_WB);
    const wql::VectorX tau_pin = pinocchio::rnea(pin_model, pin_data, q, v, a);
    const wql::VectorX tau_u = T.transpose() * tau_pin;
    const wql::VectorX predicted = evaluated.data.M * udot + evaluated.data.h;
    EXPECT_NEAR((tau_u - predicted).norm(), 0.0, 1e-7);
}

}  // namespace

TEST(PinocchioRobotModelConfigurationTest, RenamedRobotKeepsDynamicsAndRejectsDuplicates)
{
    std::ifstream input(B2W_TEST_URDF);
    ASSERT_TRUE(input.good());
    std::ostringstream buffer;
    buffer << input.rdbuf();
    std::string urdf = buffer.str();
    wql::WheelLeggedModelNames names;
    auto replaceAll = [&urdf](const std::string& from, const std::string& to) {
        std::size_t pos = 0;
        while ((pos = urdf.find(from, pos)) != std::string::npos) {
            urdf.replace(pos, from.size(), to);
            pos += to.size();
        }
    };
    for (auto& frame : names.wheel_frames) {
        replaceAll(frame, "renamed_" + frame);
        frame = "renamed_" + frame;
    }
    for (std::size_t i = 0; i < names.joints.size(); ++i) {
        if (i % 4 != 3) replaceAll(names.joints[i], "renamed_" + names.joints[i]);
        names.joints[i] = "renamed_" + names.joints[i];
    }
    const auto path = std::filesystem::temp_directory_path() /
        ("renamed_wheel_robot_" + std::to_string(getpid()) + ".urdf");
    { std::ofstream output(path); ASSERT_TRUE(output.good()); output << urdf; }
    const auto parameters = wql::SyntheticRobotModel::exampleParameters();
    wql::PinocchioRobotModel original(B2W_TEST_URDF, parameters);
    wql::PinocchioRobotModel renamed(path.string(), parameters, {}, names);
    const auto a = original.evaluate(sampleState());
    const auto b = renamed.evaluate(sampleState());
    ASSERT_TRUE(a) << a.status.message;
    ASSERT_TRUE(b) << b.status.message;
    EXPECT_NEAR((a.data.M - b.data.M).norm(), 0.0, 1e-10);
    EXPECT_NEAR((a.data.h - b.data.h).norm(), 0.0, 1e-10);
    for (std::size_t leg = 0; leg < 4; ++leg) {
        EXPECT_NEAR((a.data.wheel_center[leg].J_W - b.data.wheel_center[leg].J_W).norm(), 0.0, 1e-10);
    }
    names.joints[1] = names.joints[0];
    EXPECT_THROW((wql::PinocchioRobotModel(path.string(), parameters, {}, names)), std::invalid_argument);
    std::filesystem::remove(path);
}

TEST(JointModelMapping, SupportsExplicitOrderAndRejectsInvalidNames) {
    pinocchio::Model model;
    pinocchio::urdf::buildModel(B2W_TEST_URDF, pinocchio::JointModelFreeFlyer(), model);
    const std::array<std::string, 2> names{"FR_hip_joint", "FR_thigh_joint"};
    const auto ids = legged::resolveJointIds(model, names.begin(), names.end(), true);
    ASSERT_EQ(ids.size(), 2U);
    EXPECT_LT(ids[0], ids[1]);
    const std::array<std::string, 2> reversed{names[1], names[0]};
    EXPECT_THROW((legged::resolveJointIds(model, reversed.begin(), reversed.end(), true)), std::invalid_argument);
    const auto mapped = legged::resolveJointIds(model, reversed.begin(), reversed.end(), false);
    EXPECT_EQ(mapped[0], ids[1]);
    EXPECT_EQ(mapped[1], ids[0]);
    const std::array<std::string, 2> duplicate{names[0], names[0]};
    EXPECT_THROW((legged::resolveJointIds(model, duplicate.begin(), duplicate.end(), false)), std::invalid_argument);
    const std::array<std::string, 1> missing{"absent_joint"};
    EXPECT_THROW((legged::resolveJointIds(model, missing.begin(), missing.end(), false)), std::invalid_argument);
}
