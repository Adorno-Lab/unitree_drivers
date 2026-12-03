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
#           - Documented with the assistance of Copilot (Microsoft).
#
# ################################################################
*/

#include <unitree_drivers/DriverUnitreeLowState.h>

#include <unitree/idl/hg/LowState_.hpp>
#include <unitree/idl/hg/BmsState_.hpp>
#include <unitree/idl/go2/LowState_.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>

#include "UnitreeRobotModel.h"

#include <algorithm>
#include <atomic>
#include <mutex>
#include <stdexcept>
#include <type_traits>
#include <variant>

namespace
{

/**
 * @brief Extracts a single representative temperature (degrees Celsius) from one
 *        motor's state, regardless of which of the two message sets it belongs to.
 * @details unitree_go::msg::dds_::MotorState_::temperature() (ROBOT::H1) returns a
 *          single uint8_t already, so that branch is a plain cast. unitree_hg::msg::
 *          dds_::MotorState_::temperature() (ROBOT::G1) returns
 *          std::array<int16_t, 2> -- two independent sensors whose winding-vs-driver
 *          identity isn't documented by the SDK (see the class-level note on
 *          per-joint temperature in the header for the full rationale) -- so this
 *          returns the larger of the two, the more conservative reading for thermal
 *          monitoring.
 * @tparam MotorStateT Either unitree_hg::msg::dds_::MotorState_ or
 *         unitree_go::msg::dds_::MotorState_, deduced from @p motor by the caller's
 *         std::visit.
 */
template <typename MotorStateT>
double extract_temperature(const MotorStateT& motor)
{
    if constexpr (std::is_same_v<MotorStateT, unitree_hg::msg::dds_::MotorState_>) {
        const auto& t = motor.temperature();
        return static_cast<double>(std::max(t[0], t[1]));
    } else {
        return static_cast<double>(motor.temperature());
    }
}

} // namespace

/**
 * @brief Private implementation (pImpl) for DriverUnitreeLowState.
 *
 * @details Owns the active ChannelSubscriber (one of two possible concrete message
 *          types, selected at connect() time by the robot's MESSAGE_SET) and the
 *          most recently received rt/lowstate message, cached by value exactly as
 *          received -- mirroring DriverUnitreeArmSDK's own latest_state caching
 *          style -- rather than
 *          eagerly parsed into separate fields on every callback. Every public getter
 *          parses the cached message on demand, under low_state_mutex_, via
 *          std::visit so the same parsing code compiles against both concrete message
 *          types (they share the same accessor names: motor_state(), imu_state(),
 *          q(), dq(), tau_est(), quaternion(), gyroscope(), accelerometer(), rpy()).
 */
class DriverUnitreeLowState::Impl
{
public:
    // Only one of these is ever populated, selected at connect() time by the robot's
    // MESSAGE_SET. A variant keeps the two concrete subscriber types distinct (ChannelSubscriber<T>
    // for two different message types T) while the rest of Impl's code stays
    // robot-agnostic via std::visit.
    std::variant<unitree::robot::ChannelSubscriberPtr<unitree_hg::msg::dds_::LowState_>,
                 unitree::robot::ChannelSubscriberPtr<unitree_go::msg::dds_::LowState_>> lowstate_subscriber_;

    // The most recently received rt/lowstate message, cached by value exactly as
    // received (same style as DriverUnitreeArmSDK's Channels::latest_state), parsed
    // on demand by the public getters rather than eagerly on every callback.
    std::variant<unitree_hg::msg::dds_::LowState_, unitree_go::msg::dds_::LowState_> latest_low_state_;
    bool has_received_state_ = false;
    mutable std::mutex low_state_mutex_;

    // Only for robots whose battery comes on its own topic (RobotModel::bms_state_topic, e.g. the G1). It has its own
    // mutex, so that reading it does not wait for the much faster rt/lowstate callback.
    unitree::robot::ChannelSubscriberPtr<unitree_hg::msg::dds_::BmsState_> bms_state_subscriber_;
    unitree_hg::msg::dds_::BmsState_ latest_bms_state_;
    bool has_received_bms_state_ = false;
    mutable std::mutex bms_state_mutex_;

    std::atomic<bool> is_connected_{false};
    std::atomic<bool> is_initialized_{false};

    // Topics and limb layout of the robot (see UnitreeRobotModel.h).
    const unitree_drivers::RobotModel& model_;

    // Not used to drive any active loop (see the class-level @note in the header);
    // kept only for constructor-signature consistency with the other sub-drivers
    // DriverUnitreeG1 aggregates.
    std::shared_ptr<marinholab::sas::core::ShutdownSignaler> shutdown_signaler_;

    Impl(const std::shared_ptr<marinholab::sas::core::ShutdownSignaler>& shutdown_signaler,
         const DriverUnitreeLowState::ROBOT& robot_type)
        : model_{unitree_drivers::robot_model(robot_type)}, shutdown_signaler_{shutdown_signaler} {}

    /**
     * @brief DDS subscription callback: copies the received message into
     *        latest_low_state_ by value.
     * @tparam LowStateT Concrete message type for the active ROBOT (either
     *         unitree_hg::msg::dds_::LowState_ or unitree_go::msg::dds_::LowState_),
     *         fixed at connect() time via which specialization is bound to
     *         ChannelSubscriber::InitChannel().
     * @param msg Raw message pointer handed to us by the Unitree SDK, actually
     *        pointing to a LowStateT.
     */
    template <typename LowStateT>
    void low_state_callback(const void* msg)
    {
        std::scoped_lock lock(low_state_mutex_);
        latest_low_state_ = *static_cast<const LowStateT*>(msg);
        has_received_state_ = true;
    }

    /**
     * @brief DDS subscription callback of the battery topic: copies the received message into latest_bms_state_.
     * @param msg Raw message pointer handed to us by the Unitree SDK, pointing to a
     *        unitree_hg::msg::dds_::BmsState_.
     */
    void bms_state_callback(const void* msg)
    {
        std::scoped_lock lock(bms_state_mutex_);
        latest_bms_state_ = *static_cast<const unitree_hg::msg::dds_::BmsState_*>(msg);
        has_received_bms_state_ = true;
    }

    /**
     * @brief Extracts one field from every joint of one limb into an Eigen::VectorXd.
     * @details A member of Impl (rather than a free function) because Impl is a
     *          private nested class: a free function cannot take a reference to it
     *          as a parameter type, even from within this same file.
     * @tparam FieldFn Callable of signature `double(const MotorState&)` (any robot's
     *         MotorState_, deduced generically), e.g. a lambda calling .q(), .dq(),
     *         .tau_est(), or extract_temperature().
     * @param limb Which limb to extract (looked up in model_).
     * @param field The accessor to apply to each of the limb's motors.
     * @return An Eigen::VectorXd sized to the limb's joint count, or empty (size 0)
     *         if no rt/lowstate message has been received yet.
     * @throws std::invalid_argument if the robot has no such limb.
     */
    template <typename FieldFn>
    Eigen::VectorXd extract_limb_field(const DriverUnitreeLowState::LIMB& limb, FieldFn&& field) const
    {
        const std::vector<int>& indices = model_.limb(limb);

        std::scoped_lock lock(low_state_mutex_);
        if (!has_received_state_) {
            return Eigen::VectorXd(0);
        }

        Eigen::VectorXd out(static_cast<Eigen::Index>(indices.size()));
        std::visit([&](const auto& state) {
            const auto& motors = state.motor_state();
            for (std::size_t i = 0; i < indices.size(); ++i) {
                out(static_cast<Eigen::Index>(i)) =
                    static_cast<double>(field(motors.at(static_cast<std::size_t>(indices.at(i)))));
            }
        }, latest_low_state_);
        return out;
    }
};

/**
 * @brief Constructs the wrapper. No network I/O happens here; see connect().
 * @param shutdown_signaler Shared sas::ShutdownSignaler. Validated for consistency
 *        with the other sub-drivers but not used to drive any behavior in this class
 *        (see the class-level note in the header).
 * @param robot_type Which rt/lowstate message type to subscribe to. Fixed for the
 *        lifetime of this object (robot_type_ is const) -- construct a new instance
 *        if you need to talk to a different robot type.
 * @throws std::invalid_argument if shutdown_signaler is nullptr.
 */
DriverUnitreeLowState::DriverUnitreeLowState(const std::shared_ptr<marinholab::sas::core::ShutdownSignaler> &shutdown_signaler, const ROBOT& robot_type)
    : robot_type_{robot_type}
{
    if (shutdown_signaler == nullptr) {
        throw std::invalid_argument("DriverUnitreeLowState: shutdown_signaler must not be nullptr");
    }
    impl_ = std::make_shared<Impl>(shutdown_signaler, robot_type);
}

/**
 * @brief Calls deinitialize() then disconnect() so destruction leaves the object in
 *        a clean, unsubscribed state regardless of what lifecycle stage it was in.
 */
DriverUnitreeLowState::~DriverUnitreeLowState()
{
    deinitialize();
    disconnect();
}

/**
 * @brief Subscribes to the robot's LowState_ topic with the message type of its
 *        message set (RobotModel::message_set), and to its battery topic if it has
 *        one (RobotModel::bms_state_topic, e.g. the G1).
 * @throws std::invalid_argument if the message set doesn't match any known
 *         enumerator. This branch is currently unreachable given MESSAGE_SET's two
 *         enumerators (HG, GO) are both handled below, but it guards against a future
 *         MESSAGE_SET enumerator being added without a corresponding case here.
 */
void DriverUnitreeLowState::connect()
{
    // Precondition: unitree::robot::ChannelFactory::Instance()->Init(domain_id, network_interface)
    // must already have been called by the owning driver, same as for the aggregated
    // DriverUnitreeLocoClient and DriverUnitreeArmSDK.
    //
    // Note the topic name itself is robot-specific, not just the message type (G1:
    // "rt/lowstate", H1: "rt/lf/lowstate") -- see UnitreeRobotModel.h for the caveat
    // on the H1 topic.
    const unitree_drivers::RobotModel& model = impl_->model_;
    switch (model.message_set) {
    case unitree_drivers::MESSAGE_SET::HG:
    {
        unitree::robot::ChannelSubscriberPtr<unitree_hg::msg::dds_::LowState_> subscriber(
            new unitree::robot::ChannelSubscriber<unitree_hg::msg::dds_::LowState_>(model.low_state_topic));
        subscriber->InitChannel(
            std::bind(&Impl::low_state_callback<unitree_hg::msg::dds_::LowState_>, impl_.get(),
                      std::placeholders::_1),
            1);
        impl_->lowstate_subscriber_ = subscriber;
        break;
    }
    case unitree_drivers::MESSAGE_SET::GO:
    {
        unitree::robot::ChannelSubscriberPtr<unitree_go::msg::dds_::LowState_> subscriber(
            new unitree::robot::ChannelSubscriber<unitree_go::msg::dds_::LowState_>(model.low_state_topic));
        subscriber->InitChannel(
            std::bind(&Impl::low_state_callback<unitree_go::msg::dds_::LowState_>, impl_.get(),
                      std::placeholders::_1),
            1);
        impl_->lowstate_subscriber_ = subscriber;
        break;
    }
    default:
        throw std::invalid_argument("DriverUnitreeLowState::connect: unknown MESSAGE_SET");
    }

    // A robot whose battery is not in LowState_ publishes it on its own topic.
    if (!model.bms_state_topic.empty()) {
        impl_->bms_state_subscriber_.reset(
            new unitree::robot::ChannelSubscriber<unitree_hg::msg::dds_::BmsState_>(model.bms_state_topic));
        impl_->bms_state_subscriber_->InitChannel(
            std::bind(&Impl::bms_state_callback, impl_.get(), std::placeholders::_1), 1);
    }
    impl_->is_connected_ = true;
}

/**
 * @brief Marks this object ready for use.
 * @details There is no background loop to start (see the class-level note); this
 *          only flips a flag.
 * @throws std::runtime_error if connect() has not been called yet.
 */
void DriverUnitreeLowState::initialize()
{
    if (!impl_->is_connected_) {
        throw std::runtime_error("DriverUnitreeLowState::initialize: Cannot initialize: not connected");
    }
    impl_->is_initialized_ = true;
}

/**
 * @brief Marks this object as no longer initialized.
 * @details No blocking behavior: there is no control loop or publisher to ramp down
 *          (see the class-level note).
 */
void DriverUnitreeLowState::deinitialize()
{
    impl_->is_initialized_ = false;
}

/**
 * @brief Unsubscribes from rt/lowstate (and the battery topic, if the robot has one).
 * @details No-op if not currently connected. Calls deinitialize() first if still
 *          initialized, then releases the active subscriber (whichever alternative
 *          of the variant is populated) via std::visit, and the battery subscriber.
 */
void DriverUnitreeLowState::disconnect()
{
    if (impl_->is_connected_) {
        if (impl_->is_initialized_) {
            deinitialize();
        }
        std::visit([](auto& subscriber) { subscriber.reset(); }, impl_->lowstate_subscriber_);
        impl_->bms_state_subscriber_.reset();
        impl_->is_connected_ = false;
    }
}

/**
 * @brief Returns the number of joint slots in the underlying rt/lowstate message.
 * @return 35 for G1 (or, per the H1 message-set caveat above, whichever the active
 *         message reports), or 0 if no rt/lowstate message has been received yet.
 */
std::size_t DriverUnitreeLowState::num_joints() const
{
    std::scoped_lock lock(impl_->low_state_mutex_);
    if (!impl_->has_received_state_) {
        return 0;
    }
    return std::visit([](const auto& state) { return state.motor_state().size(); },
                      impl_->latest_low_state_);
}

/**
 * @brief Returns every joint's last measured position.
 * @return A std::vector<double> of joint positions, in radians, indexed as in the
 *         underlying LowState_::motor_state() array (see the class-level note on
 *         full-array joint order). Empty if no rt/lowstate message has been
 *         received yet.
 */
std::vector<double> DriverUnitreeLowState::get_joint_positions() const
{
    std::scoped_lock lock(impl_->low_state_mutex_);
    std::vector<double> out;
    if (!impl_->has_received_state_) {
        return out;
    }
    std::visit([&](const auto& state) {
        const auto& motors = state.motor_state();
        out.resize(motors.size());
        for (std::size_t i = 0; i < motors.size(); ++i) {
            out.at(i) = static_cast<double>(motors.at(i).q());
        }
    }, impl_->latest_low_state_);
    return out;
}

/**
 * @brief Returns every joint's last measured velocity.
 * @return A std::vector<double> of joint velocities, in rad/s, indexed as in the
 *         underlying LowState_::motor_state() array (see the class-level note on
 *         full-array joint order). Empty if no rt/lowstate message has been
 *         received yet.
 */
std::vector<double> DriverUnitreeLowState::get_joint_velocities() const
{
    std::scoped_lock lock(impl_->low_state_mutex_);
    std::vector<double> out;
    if (!impl_->has_received_state_) {
        return out;
    }
    std::visit([&](const auto& state) {
        const auto& motors = state.motor_state();
        out.resize(motors.size());
        for (std::size_t i = 0; i < motors.size(); ++i) {
            out.at(i) = static_cast<double>(motors.at(i).dq());
        }
    }, impl_->latest_low_state_);
    return out;
}

/**
 * @brief Returns every joint's last estimated torque.
 * @return A std::vector<double> of estimated joint torques, in Nm, indexed as in
 *         the underlying LowState_::motor_state() array (see the class-level note
 *         on full-array joint order). Empty if no rt/lowstate message has been
 *         received yet.
 */
std::vector<double> DriverUnitreeLowState::get_joint_torques() const
{
    std::scoped_lock lock(impl_->low_state_mutex_);
    std::vector<double> out;
    if (!impl_->has_received_state_) {
        return out;
    }
    std::visit([&](const auto& state) {
        const auto& motors = state.motor_state();
        out.resize(motors.size());
        for (std::size_t i = 0; i < motors.size(); ++i) {
            out.at(i) = static_cast<double>(motors.at(i).tau_est());
        }
    }, impl_->latest_low_state_);
    return out;
}

/**
 * @brief Returns every joint's last measured temperature.
 * @return A std::vector<double> of joint temperatures, in degrees Celsius, indexed
 *         as in the underlying LowState_::motor_state() array (see the class-level
 *         note on full-array joint order). For ROBOT::G1 each entry is the larger
 *         of that joint's two onboard sensor readings -- see the class-level note
 *         on per-joint temperature for why. Empty if no rt/lowstate message has been
 *         received yet.
 */
std::vector<double> DriverUnitreeLowState::get_joint_temperatures() const
{
    std::scoped_lock lock(impl_->low_state_mutex_);
    std::vector<double> out;
    if (!impl_->has_received_state_) {
        return out;
    }
    std::visit([&](const auto& state) {
        const auto& motors = state.motor_state();
        out.resize(motors.size());
        for (std::size_t i = 0; i < motors.size(); ++i) {
            out.at(i) = extract_temperature(motors.at(i));
        }
    }, impl_->latest_low_state_);
    return out;
}

/**
 * @brief Returns the last received IMU reading.
 * @return An IMUData; its `valid` field is false if no rt/lowstate message has been
 *         received yet, in which case the rest of the fields are default-initialized
 *         (zeros).
 */
DriverUnitreeLowState::IMUData DriverUnitreeLowState::get_imu_data() const
{
    std::scoped_lock lock(impl_->low_state_mutex_);
    IMUData out;
    out.valid = impl_->has_received_state_;
    if (!impl_->has_received_state_) {
        return out;
    }
    std::visit([&](const auto& state) {
        const auto& imu = state.imu_state();
        for (int i = 0; i < 4; ++i) {
            out.quaternion.at(static_cast<std::size_t>(i)) = static_cast<double>(imu.quaternion().at(i));
        }
        for (int i = 0; i < 3; ++i) {
            out.gyroscope.at(static_cast<std::size_t>(i)) = static_cast<double>(imu.gyroscope().at(i));
            out.accelerometer.at(static_cast<std::size_t>(i)) = static_cast<double>(imu.accelerometer().at(i));
            out.rpy.at(static_cast<std::size_t>(i)) = static_cast<double>(imu.rpy().at(i));
        }
    }, impl_->latest_low_state_);
    return out;
}

/**
 * @brief Returns the battery's last reported state of charge.
 * @details ROBOT::G1: from the BmsState_ of RobotModel::bms_state_topic, since unitree_hg::msg::dds_::LowState_ has
 *          no battery field. ROBOT::H1: from the bms_state() field of unitree_go::msg::dds_::LowState_. For the H1, std::visit
 *          dispatches on the active alternative of latest_low_state_ rather than switching on robot_type_ directly,
 *          so this stays correct even if the ROBOT-to-message-type mapping in connect() is ever changed (see the
 *          class-level warning on the H1 message-set ambiguity).
 * @return State of charge as a percentage in [0, 100].
 * @throws std::runtime_error if no battery message (G1) or no rt/lowstate message (H1) has been received yet, or if
 *         the active H1 message type has no bms_state_ field (unitree_hg).
 */
double DriverUnitreeLowState::get_state_of_charge() const
{
    const std::string& bms_state_topic = impl_->model_.bms_state_topic;
    if (!bms_state_topic.empty()) {
        std::scoped_lock lock(impl_->bms_state_mutex_);
        if (!impl_->has_received_bms_state_) {
            throw std::runtime_error("DriverUnitreeLowState::get_state_of_charge: no " + bms_state_topic
                                     + " message received yet");
        }
        return static_cast<double>(impl_->latest_bms_state_.soc());
    }

    std::scoped_lock lock(impl_->low_state_mutex_);
    if (!impl_->has_received_state_) {
        throw std::runtime_error("DriverUnitreeLowState::get_state_of_charge: no rt/lowstate message received yet");
    }

    double soc = 0.0;
    bool supported = false;
    std::visit([&](const auto& state) {
        using StateT = std::decay_t<decltype(state)>;
        if constexpr (std::is_same_v<StateT, unitree_go::msg::dds_::LowState_>) {
            soc = static_cast<double>(state.bms_state().soc());
            supported = true;
        }
    }, impl_->latest_low_state_);

    if (!supported) {
        throw std::runtime_error(
            "DriverUnitreeLowState::get_state_of_charge: not available for this robot type -- "
            "the active rt/lowstate message (unitree_hg) declares no bms_state_ field; see the class-level "
            "@note on battery state of charge");
    }
    return soc;
}

// --- Per-limb (and waist) convenience getters ---

/**
 * @brief Returns the number of joints in the given limb (or WAIST) for this
 *        instance's robot type.
 * @param limb Which limb (or WAIST) to query.
 * @return The joint count for @p limb under robot_type_'s layout (e.g. 7 for G1's
 *         LEFT_ARM, 4 for H1's LEFT_ARM; 3 for G1's WAIST, 1 for H1's WAIST). This is
 *         a static property of (robot_type_, limb), looked up in the robot model, so
 *         unlike the getters below it doesn't require a message to have been
 *         received yet.
 * @throws std::invalid_argument if the robot has no such limb.
 */
std::size_t DriverUnitreeLowState::num_joints(const LIMB& limb) const
{
    return impl_->model_.limb(limb).size();
}

/**
 * @brief Returns the given limb's (or the waist's) last measured joint positions.
 * @param limb Which limb (or WAIST) to read.
 * @return An Eigen::VectorXd of joint positions, in radians, sized and ordered per
 *         the class-level note on limb layouts for robot_type_. Empty (size 0) if
 *         no rt/lowstate message has been received yet.
 */
Eigen::VectorXd DriverUnitreeLowState::get_joint_positions(const LIMB& limb) const
{
    return impl_->extract_limb_field(limb,
                                     [](const auto& motor) { return motor.q(); });
}

/**
 * @brief Returns the given limb's (or the waist's) last measured joint velocities.
 * @param limb Which limb (or WAIST) to read.
 * @return An Eigen::VectorXd of joint velocities, in rad/s, sized and ordered per
 *         the class-level note on limb layouts for robot_type_. Empty (size 0) if
 *         no rt/lowstate message has been received yet.
 */
Eigen::VectorXd DriverUnitreeLowState::get_joint_velocities(const LIMB& limb) const
{
    return impl_->extract_limb_field(limb,
                                     [](const auto& motor) { return motor.dq(); });
}

/**
 * @brief Returns the given limb's (or the waist's) last estimated joint torques.
 * @param limb Which limb (or WAIST) to read.
 * @return An Eigen::VectorXd of estimated joint torques, in Nm, sized and ordered
 *         per the class-level note on limb layouts for robot_type_. Empty (size 0)
 *         if no rt/lowstate message has been received yet.
 */
Eigen::VectorXd DriverUnitreeLowState::get_joint_torques(const LIMB& limb) const
{
    return impl_->extract_limb_field(limb,
                                     [](const auto& motor) { return motor.tau_est(); });
}

/**
 * @brief Returns the given limb's (or the waist's) last measured joint temperatures.
 * @param limb Which limb (or WAIST) to read.
 * @return An Eigen::VectorXd of joint temperatures, in degrees Celsius, sized and
 *         ordered per the class-level note on limb layouts for robot_type_. For
 *         ROBOT::G1 each entry is the larger of that joint's two onboard sensor
 *         readings -- see the class-level note on per-joint temperature for why.
 *         Empty (size 0) if no rt/lowstate message has been received yet.
 */
Eigen::VectorXd DriverUnitreeLowState::get_joint_temperatures(const LIMB& limb) const
{
    return impl_->extract_limb_field(limb,
                                     [](const auto& motor) { return extract_temperature(motor); });
}
