/*
#    Copyright (c) 2024-2026 Adorno-Lab
#
#    This is free software: you can redistribute it and/or modify
#    it under the terms of the GNU Lesser General Public License as published by
#    the Free Software Foundation, either version 2.1 of the License, or
#    (at your option) any later version.
#
#    This software is distributed in the hope that it will be useful,
#    but WITHOUT ANY WARRANTY; without even the implied warranty of
#    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
#    GNU Lesser General Public License for more details.
#
#    You should have received a copy of the GNU Lesser General Public License
#    along with this software. If not, see <https://www.gnu.org/licenses/>.
#
# ################################################################
#
#   Author: - Juan Jose Quiroz Omana (email: juanjose.quirozomana@manchester.ac.uk)
#
#   Acknowledgement: The H1 data is based on the developments by
#                    Daniel S. J. Derwent (email: daniel.derwent@manchester.ac.uk)
#                    in https://github.com/Adorno-Lab/sas_robot_driver_unitree_h1
#
# ################################################################
*/

#pragma once

/**
 * @file UnitreeRobotModel.h
 * @brief The robot-specific data (message set, topics, joint layouts, arm_sdk
 *        parameters), in one place. Private to the library: not installed.
 *
 * @details Every driver reads its robot data from robot_model() instead of keeping its
 *          own copy, so a joint index or a topic name is written exactly once. Adding a
 *          robot means adding one make_*_model() function and one case in
 *          robot_model(). The drivers call robot_model(), which builds each model
 *          once; make_*_model() builds a new copy on every call.
 *
 *          Header-only (inline) because each driver is its own shared library.
 */

#include <unitree_drivers/UnitreeRobot.h>

#include <map>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace unitree_drivers
{

/**
 * @brief The DDS message set of a robot, which fixes the C++ types of its LowState_
 *        and LowCmd_ messages.
 * @details The drivers pick the message types from this, never from the ROBOT, so a
 *          new robot that uses an existing message set needs no driver code.
 */
enum class MESSAGE_SET{
    HG, ///< unitree_hg::msg::dds_ (idl/hg): G1, H1-2, H2, R1.
    GO  ///< unitree_go::msg::dds_ (idl/go2): H1, Go2, Go2W, B2, B2W.
};

/**
 * @brief The rt/arm_sdk parameters of a robot. The controlled joints are the
 *        LEFT_ARM, RIGHT_ARM and WAIST limbs of RobotModel::limbs, in that order, and
 *        every per-joint vector below follows that order.
 */
struct ArmSdkModel
{
    std::string topic;               ///< Command topic.
    int weight_index{};              ///< Motor slot whose q carries the blend weight.
    std::vector<float> default_kp;   ///< Per-joint default position gain (Nm/rad).
    std::vector<float> default_kd;   ///< Per-joint default velocity gain (Nm*s/rad).
    std::vector<float> lower_limits; ///< Per-joint target lower bound (rad); empty = no clamping.
    std::vector<float> upper_limits; ///< Per-joint target upper bound (rad); empty = no clamping.
};

/**
 * @brief Everything about a robot that the drivers need and that differs between
 *        robots.
 */
struct RobotModel
{
    std::string name;                        ///< Short lower-case name, e.g. "g1". Used in thread names.
    MESSAGE_SET message_set{};               ///< DDS message types of LowState_ and LowCmd_.
    std::string low_state_topic;             ///< LowState_ topic.
    std::string low_cmd_topic;               ///< LowCmd_ topic.
    std::string bms_state_topic;             ///< BmsState_ topic. Empty if the battery is in LowState_.
    std::map<LIMB, std::vector<int>> limbs;  ///< Motor slots of each limb, in physical joint order. Absent = no such limb.
    std::optional<ArmSdkModel> arm_sdk;      ///< std::nullopt if the robot has no rt/arm_sdk.

    /**
     * @brief The motor slots of @p limb.
     * @throws std::invalid_argument if this robot has no such limb.
     */
    const std::vector<int>& limb(const LIMB& limb) const
    {
        const auto it = limbs.find(limb);
        if (it == limbs.end()) {
            throw std::invalid_argument("unitree_drivers: the " + name + " has no such LIMB");
        }
        return it->second;
    }
};

/**
 * @brief G1 (unitree_hg, 35 motor slots).
 * @details Joint indices verified against unitreerobotics/unitree_sdk2's
 *          example/g1/low_level/g1_ankle_swing_example.cpp (G1JointIndex) and
 *          example/g1/high_level/g1_arm7_sdk_dds_example.cpp.
 */
inline RobotModel make_g1_model()
{
    RobotModel model;
    model.name = "g1";
    model.message_set = MESSAGE_SET::HG;
    model.low_state_topic = "rt/lowstate";
    model.low_cmd_topic = "rt/lowcmd";
    // The G1 LowState_ has no battery field, so the battery comes in its own message,
    // on this topic at about 20 Hz. The topic is not in unitree_sdk2; it was checked on
    // a G1 (27 Oct 2026).
    model.bms_state_topic = "rt/lf/bmsstate";
    model.limbs = {
        {LIMB::LEFT_ARM,  {15, 16, 17, 18, 19, 20, 21}}, // ShoulderPitch, ShoulderRoll, ShoulderYaw, Elbow, WristRoll, WristPitch, WristYaw
        {LIMB::RIGHT_ARM, {22, 23, 24, 25, 26, 27, 28}}, // same 7 joints, right side
        {LIMB::LEFT_LEG,  {0, 1, 2, 3, 4, 5}},           // HipPitch, HipRoll, HipYaw, Knee, AnklePitch, AnkleRoll
        {LIMB::RIGHT_LEG, {6, 7, 8, 9, 10, 11}},         // same 6 joints, right side
        {LIMB::WAIST,     {12, 13, 14}},                 // WaistYaw, WaistRoll, WaistPitch
    };

    ArmSdkModel arm;
    arm.topic = "rt/arm_sdk";
    arm.weight_index = 29; // kNotUsedJoint
    // Gains of Unitree's G1 teleoperation (xr_teleoperate, teleop/robot_control/robot_arm.py):
    // shoulders/elbow kp_low/kd_low, wrists kp_wrist/kd_wrist, waist kp_high/kd_high.
    arm.default_kp = {
        80, 80, 80, 80, 40, 40, 40,   // left arm
        80, 80, 80, 80, 40, 40, 40,   // right arm
        300, 300, 300                 // waist
    };
    arm.default_kd = {
        3, 3, 3, 3, 1.5, 1.5, 1.5,
        3, 3, 3, 3, 1.5, 1.5, 1.5,
        3, 3, 3
    };
    model.arm_sdk = std::move(arm);
    return model;
}

/**
 * @brief H1 (legacy generation, unitree_go, 20 motor slots).
 * @details Joint indices verified against unitreerobotics/unitree_sdk2's
 *          example/h1/low_level/motors.hpp (JointIndex) and
 *          example/h1/high_level/h1_arm_sdk_dds_example.cpp, and DriverUnitreeH1
 *          (sas_robot_driver_unitree_h1). Compared with the G1: one ankle joint per leg,
 *          a one-joint waist, and no wrists. Index 9 (kNotUsedJoint) belongs to no limb.
 */
inline RobotModel make_h1_model()
{
    RobotModel model;
    model.name = "h1";
    // unitree_sdk2's H1 low-level examples use both sets; this is the one run against
    // the physical H1 (see the @warning on the H1 message set in DriverUnitreeLowState.h).
    model.message_set = MESSAGE_SET::GO;
    // The Adorno-Lab team's own internal testing recalled using
    // unitree_go::msg::dds_::LowState_ on "rt/lf/lowstate" rather than "rt/lowstate" --
    // plausibly a legacy topic name tied to that generation's low-level state bridge --
    // and that is what sas_robot_driver_unitree_h1 has run against the physical H1.
    // unitree_sdk2's own H1 arm example reads hg::LowState_ from rt/lowstate; verify
    // against your actual H1 hardware/firmware before relying on it (see the @warning
    // on the H1 message set in DriverUnitreeLowState.h).
    model.low_state_topic = "rt/lf/lowstate";
    // Per unitreerobotics/xr_teleoperate's kTopicLowCommand_Debug, used identically for
    // G1, H1-2 and H1.
    model.low_cmd_topic = "rt/lowcmd";
    model.limbs = {
        {LIMB::LEFT_ARM,  {16, 17, 18, 19}}, // ShoulderPitch, ShoulderRoll, ShoulderYaw, Elbow
        {LIMB::RIGHT_ARM, {12, 13, 14, 15}}, // ShoulderPitch, ShoulderRoll, ShoulderYaw, Elbow
        {LIMB::LEFT_LEG,  {7, 3, 4, 5, 10}}, // HipYaw, HipRoll, HipPitch, Knee, Ankle
        {LIMB::RIGHT_LEG, {8, 0, 1, 2, 11}}, // HipYaw, HipRoll, HipPitch, Knee, Ankle
        {LIMB::WAIST,     {6}},              // WaistYaw
    };

    ArmSdkModel arm;
    arm.topic = "rt/arm_sdk";
    arm.weight_index = 9; // kNotUsedJoint
    // Gains of example/h1/high_level/h1_arm_sdk_dds_example.cpp, for every joint.
    arm.default_kp.assign(9, 60.0f);
    arm.default_kd.assign(9, 1.5f);
    // Position limits from DriverUnitreeH1, shrunk by the same 0.15 rad margin it applies.
    constexpr float kMargin = 0.15f;
    const std::vector<std::pair<float,float>> limits = {
        {-2.87f, 2.87f}, {-0.34f, 3.11f}, {-1.30f, 4.45f}, {-1.25f, 2.61f},  // left arm
        {-2.87f, 2.87f}, {-3.11f, 0.34f}, {-4.45f, 1.30f}, {-1.25f, 2.61f},  // right arm
        {-2.35f, 2.35f}                                                     // waist yaw
    };
    for (const auto& [lo, hi] : limits) {
        arm.lower_limits.push_back(lo + kMargin);
        arm.upper_limits.push_back(hi - kMargin);
    }
    model.arm_sdk = std::move(arm);
    return model;
}

/**
 * @brief The model of @p robot. Built once, on first use (function-local statics, so
 *        no non-local objects with dynamic initialization).
 * @throws std::invalid_argument if @p robot is not a known enumerator.
 */
inline const RobotModel& robot_model(const ROBOT& robot)
{
    switch (robot) {
    case ROBOT::G1: { static const RobotModel model = make_g1_model(); return model; }
    case ROBOT::H1: { static const RobotModel model = make_h1_model(); return model; }
    }
    throw std::invalid_argument("unitree_drivers: unknown ROBOT");
}

} // namespace unitree_drivers
