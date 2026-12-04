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
 * @file UnitreeSubscriber.h
 * @brief A DDS subscription that can be destroyed while messages arrive. Private to the
 *        library: not installed.
 */

#include <unitree/robot/channel/channel_factory.hpp>

#include <cstdint>
#include <functional>
#include <memory>
#include <string>

namespace unitree_drivers
{

/**
 * @brief Subscribes to a topic like unitree::robot::ChannelSubscriber, but can be
 *        destroyed while messages arrive.
 *
 * @details unitree::robot::ChannelSubscriber (unitree_sdk2) closes its CycloneDDS reader
 *          by dropping the last reference to it. If a message callback is running at
 *          that moment, CycloneDDS asserts in EntityDelegate::prevent_callbacks(), and
 *          the callback throws dds::core::NullReferenceError from DataReader::take():
 *          either one aborts the process. This happens whenever a subscriber is
 *          destroyed while its topic streams, e.g. the robot's rt/lowstate at 500 Hz.
 *
 *          This class closes the reader explicitly, while a reference keeps it alive,
 *          before releasing it. close() waits for a callback in progress and stops new
 *          ones, as the comment in CycloneDDS's prevent_callbacks() advises.
 *
 * @note The handler can run until the destructor returns, so everything it uses must
 *       outlive this object: declare the Subscriber after those members.
 *
 * @tparam MSG The DDS message type.
 */
template <typename MSG>
class Subscriber
{
public:
    /**
     * @brief Subscribes to @p topic. unitree::robot::ChannelFactory::Init() must have
     *        been called.
     * @param handler Called with a pointer to each message received.
     * @param queue_len As in unitree::robot::ChannelSubscriber::InitChannel(): 0 calls
     *        @p handler from the DDS thread, a positive value from a thread of its own,
     *        through a queue of that length.
     */
    Subscriber(const std::string& topic, const std::function<void(const void*)>& handler, const int32_t& queue_len = 0)
        : channel_{unitree::robot::ChannelFactory::Instance()->CreateRecvChannel<MSG>(topic, handler, queue_len)}
    {}

    Subscriber(const Subscriber&) = delete;
    Subscriber& operator=(const Subscriber&) = delete;
    Subscriber(Subscriber&&) = delete;
    Subscriber& operator=(Subscriber&&) = delete;

    /// Waits for a callback in progress, then unsubscribes.
    ~Subscriber()
    {
        try {
            // A copy of the reader, so that it stays alive while it closes.
            auto reader = channel_->GetReader()->GetNative();
            reader.close();
        } catch (...) {
            // Nothing to do in a destructor; releasing channel_ below still unsubscribes.
        }
    }

private:
    unitree::robot::ChannelPtr<MSG> channel_;
};

template <typename MSG>
using SubscriberPtr = std::unique_ptr<Subscriber<MSG>>;

} // namespace unitree_drivers
