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
# ################################################################
*/

#pragma once

/**
 * @file UnitreeRobot.h
 * @brief The robot and limb identifiers shared by every driver.
 *
 * @details Each driver exposes these under its own name too (e.g.
 *          DriverUnitreeLowState::ROBOT is unitree_drivers::ROBOT), so code written
 *          against the per-class names keeps compiling.
 */
namespace unitree_drivers
{

/// The supported robots.
enum class ROBOT{G1, H1};

/**
 * @brief The joint groups of a robot.
 *
 * @details Covers the robots of unitree_sdk2, including ones not supported yet. Not
 *          every robot has every limb: asking a driver for a limb its robot does not
 *          have throws std::invalid_argument. Which joints each limb has, and in which
 *          order, is robot-specific (see each driver's note on limb layouts).
 *
 */
enum class LIMB{
    // Humanoids (G1, H1, H1-2, H2, R1)
    LEFT_ARM,
    RIGHT_ARM,
    LEFT_LEG,
    RIGHT_LEG,
    WAIST,
    HEAD,             ///< H2: HeadPitch, HeadYaw.

    // Quadrupeds (Go2, Go2W, B2, B2W, A2, AS2), in unitree_sdk2's leg order
    FRONT_RIGHT_LEG,  ///< Hip, Thigh, Calf.
    FRONT_LEFT_LEG,   ///< Hip, Thigh, Calf.
    REAR_RIGHT_LEG,   ///< Hip, Thigh, Calf.
    REAR_LEFT_LEG,    ///< Hip, Thigh, Calf.

    // Wheeled quadrupeds (Go2W, B2W): one velocity-controlled wheel per leg
    FRONT_RIGHT_WHEEL,
    FRONT_LEFT_WHEEL,
    REAR_RIGHT_WHEEL,
    REAR_LEFT_WHEEL,

    TORSO [[deprecated("Use LIMB::WAIST.")]] = WAIST
};

} // namespace unitree_drivers
