// Copyright 2025 Enactic, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <linux/can.h>

#include <openarm/hexmovr_motor/hexmovr_motor_device_collection.hpp>
#include <stdexcept>
#include <string>

namespace openarm::hexmovr_motor {
namespace {

void validate_count(size_t expected, size_t actual, const char* name) {
    if (expected != actual) {
        throw std::invalid_argument(std::string(name) + " count must match HexMovr motor count.");
    }
}

}  // namespace

HexmovrDeviceCollection::HexmovrDeviceCollection(canbus::CANSocket& can_socket)
    : can_socket_(can_socket),
      device_collection_(std::make_unique<canbus::CANDeviceCollection>(can_socket_)) {}

void HexmovrDeviceCollection::init_motor_devices(const std::vector<uint32_t>& send_can_ids,
                                                 const std::vector<uint32_t>& recv_can_ids,
                                                 const std::vector<MITLimits>& mit_limits) {
    if (send_can_ids.size() != recv_can_ids.size()) {
        throw std::invalid_argument("Hexmovr send CAN IDs and receive CAN IDs must match.");
    }
    if (!mit_limits.empty() && mit_limits.size() != send_can_ids.size()) {
        throw std::invalid_argument("Hexmovr MIT limits must be empty or match motor count.");
    }

    motors_.reserve(send_can_ids.size());
    devices_.reserve(send_can_ids.size());
    for (size_t i = 0; i < send_can_ids.size(); ++i) {
        MITLimits limits = mit_limits.empty() ? MITLimits{} : mit_limits[i];
        motors_.emplace_back(send_can_ids[i], recv_can_ids[i], limits);
        auto device = std::make_shared<HexmovrCANDevice>(motors_.back(), CAN_SFF_MASK,
                                                         can_socket_.is_canfd_enabled());
        devices_.push_back(device);
        device_collection_->add_device(device);
    }
}

void HexmovrDeviceCollection::clear_error_one(int i) {
    auto device = devices_.at(i);
    send_command_to_device(device,
                           CanPacketEncoder::create_clear_error_command(device->get_motor()));
}

void HexmovrDeviceCollection::clear_error_all() {
    for (auto& device : devices_) {
        send_command_to_device(device,
                               CanPacketEncoder::create_clear_error_command(device->get_motor()));
    }
}

void HexmovrDeviceCollection::invalidate_states() {
    for (auto& motor : motors_) {
        motor.invalidate_state();
    }
}

void HexmovrDeviceCollection::free_one(int i) {
    auto device = devices_.at(i);
    send_command_to_device(device,
                           CanPacketEncoder::create_free_motor_command(device->get_motor()));
}

void HexmovrDeviceCollection::free_all() {
    for (auto& device : devices_) {
        send_command_to_device(device,
                               CanPacketEncoder::create_free_motor_command(device->get_motor()));
    }
}

void HexmovrDeviceCollection::set_zero(int i) {
    auto device = devices_.at(i);
    send_command_to_device(device, CanPacketEncoder::create_set_zero_command(device->get_motor()));
}

void HexmovrDeviceCollection::set_zero_all() {
    for (auto& device : devices_) {
        send_command_to_device(device,
                               CanPacketEncoder::create_set_zero_command(device->get_motor()));
    }
}

void HexmovrDeviceCollection::read_current_one(int i) {
    auto device = devices_.at(i);
    send_command_to_device(device,
                           CanPacketEncoder::create_read_current_command(device->get_motor()));
}

void HexmovrDeviceCollection::read_current_all() {
    for (auto& device : devices_) {
        send_command_to_device(device,
                               CanPacketEncoder::create_read_current_command(device->get_motor()));
    }
}

void HexmovrDeviceCollection::read_velocity_one(int i) {
    auto device = devices_.at(i);
    send_command_to_device(device,
                           CanPacketEncoder::create_read_velocity_command(device->get_motor()));
}

void HexmovrDeviceCollection::read_velocity_all() {
    for (auto& device : devices_) {
        send_command_to_device(device,
                               CanPacketEncoder::create_read_velocity_command(device->get_motor()));
    }
}

void HexmovrDeviceCollection::read_position_one(int i) {
    auto device = devices_.at(i);
    send_command_to_device(device,
                           CanPacketEncoder::create_read_position_command(device->get_motor()));
}

void HexmovrDeviceCollection::read_position_all() {
    for (auto& device : devices_) {
        send_command_to_device(device,
                               CanPacketEncoder::create_read_position_command(device->get_motor()));
    }
}

void HexmovrDeviceCollection::read_version_one(int i) {
    auto device = devices_.at(i);
    send_command_to_device(device,
                           CanPacketEncoder::create_read_version_command(device->get_motor()));
}

void HexmovrDeviceCollection::read_version_all() {
    for (auto& device : devices_) {
        send_command_to_device(device,
                               CanPacketEncoder::create_read_version_command(device->get_motor()));
    }
}

void HexmovrDeviceCollection::read_motor_param_one(int i) {
    auto device = devices_.at(i);
    send_command_to_device(device,
                           CanPacketEncoder::create_read_motor_param_command(device->get_motor()));
}

void HexmovrDeviceCollection::read_motor_param_all() {
    for (auto& device : devices_) {
        send_command_to_device(
            device, CanPacketEncoder::create_read_motor_param_command(device->get_motor()));
    }
}

void HexmovrDeviceCollection::read_control_param_one(int i, ControlParam param) {
    auto device = devices_.at(i);
    send_command_to_device(
        device, CanPacketEncoder::create_read_control_param_command(device->get_motor(), param));
}

void HexmovrDeviceCollection::read_control_param_all(ControlParam param) {
    for (auto& device : devices_) {
        send_command_to_device(device, CanPacketEncoder::create_read_control_param_command(
                                           device->get_motor(), param));
    }
}

void HexmovrDeviceCollection::read_all_control_params_one(int i) {
    read_control_param_one(i, ControlParam::POSITION_MAX_SPEED);
    read_control_param_one(i, ControlParam::MAX_Q_CURRENT);
    read_control_param_one(i, ControlParam::CURRENT_SLOPE);
    read_control_param_one(i, ControlParam::VELOCITY_ACCELERATION);
    read_control_param_one(i, ControlParam::POSITION_KP);
    read_control_param_one(i, ControlParam::POSITION_KI);
    read_control_param_one(i, ControlParam::VELOCITY_KP);
    read_control_param_one(i, ControlParam::VELOCITY_KI);
}

void HexmovrDeviceCollection::read_all_control_params_all() {
    read_control_param_all(ControlParam::POSITION_MAX_SPEED);
    read_control_param_all(ControlParam::MAX_Q_CURRENT);
    read_control_param_all(ControlParam::CURRENT_SLOPE);
    read_control_param_all(ControlParam::VELOCITY_ACCELERATION);
    read_control_param_all(ControlParam::POSITION_KP);
    read_control_param_all(ControlParam::POSITION_KI);
    read_control_param_all(ControlParam::VELOCITY_KP);
    read_control_param_all(ControlParam::VELOCITY_KI);
}

void HexmovrDeviceCollection::write_control_param_one(int i, ControlParam param, double value) {
    auto device = devices_.at(i);
    send_command_to_device(device, CanPacketEncoder::create_write_control_param_command(
                                       device->get_motor(), param, value));
}

void HexmovrDeviceCollection::write_control_param_all(ControlParam param,
                                                      const std::vector<double>& values) {
    validate_count(devices_.size(), values.size(), "control parameter value");
    for (size_t i = 0; i < values.size(); ++i) {
        write_control_param_one(static_cast<int>(i), param, values[i]);
    }
}

void HexmovrDeviceCollection::read_device_address_one(int i) {
    auto device = devices_.at(i);
    send_command_to_device(
        device, CanPacketEncoder::create_read_device_address_command(device->get_motor()));
}

void HexmovrDeviceCollection::read_device_address_all() {
    for (auto& device : devices_) {
        send_command_to_device(
            device, CanPacketEncoder::create_read_device_address_command(device->get_motor()));
    }
}

void HexmovrDeviceCollection::write_device_address_one(int i, uint8_t device_address) {
    auto device = devices_.at(i);
    send_command_to_device(device, CanPacketEncoder::create_write_device_address_command(
                                       device->get_motor(), device_address));
}

void HexmovrDeviceCollection::read_mit_limits_one(int i) {
    auto device = devices_.at(i);
    send_command_to_device(device,
                           CanPacketEncoder::create_read_mit_limits_command(device->get_motor()));
}

void HexmovrDeviceCollection::read_mit_limits_all() {
    for (auto& device : devices_) {
        send_command_to_device(
            device, CanPacketEncoder::create_read_mit_limits_command(device->get_motor()));
    }
}

void HexmovrDeviceCollection::write_mit_limits_one(int i, const MITLimits& limits) {
    auto device = devices_.at(i);
    send_command_to_device(
        device, CanPacketEncoder::create_write_mit_limits_command(device->get_motor(), limits));
}

void HexmovrDeviceCollection::write_mit_limits_all(const std::vector<MITLimits>& limits) {
    validate_count(devices_.size(), limits.size(), "MIT limits");
    for (size_t i = 0; i < limits.size(); ++i) {
        write_mit_limits_one(static_cast<int>(i), limits[i]);
    }
}

void HexmovrDeviceCollection::read_mit_state_one(int i) {
    auto device = devices_.at(i);
    send_command_to_device(device,
                           CanPacketEncoder::create_read_mit_state_command(device->get_motor()));
}

void HexmovrDeviceCollection::read_mit_state_all() {
    for (auto& device : devices_) {
        send_command_to_device(
            device, CanPacketEncoder::create_read_mit_state_command(device->get_motor()));
    }
}

void HexmovrDeviceCollection::read_advanced_param_one(int i, AdvancedParam param) {
    auto device = devices_.at(i);
    send_command_to_device(
        device, CanPacketEncoder::create_read_advanced_param_command(device->get_motor(), param));
}

void HexmovrDeviceCollection::read_advanced_param_all(AdvancedParam param) {
    for (auto& device : devices_) {
        send_command_to_device(device, CanPacketEncoder::create_read_advanced_param_command(
                                           device->get_motor(), param));
    }
}

void HexmovrDeviceCollection::read_all_advanced_params_one(int i) {
    read_advanced_param_one(i, AdvancedParam::TRAPEZOID_ACCELERATION);
    read_advanced_param_one(i, AdvancedParam::TRAPEZOID_DECELERATION);
    read_advanced_param_one(i, AdvancedParam::POSITION_FILTER_BANDWIDTH);
    read_advanced_param_one(i, AdvancedParam::POSITION_FILTER_INERTIA);
    read_advanced_param_one(i, AdvancedParam::POSITION_FILTER_FEEDFORWARD_CURRENT);
}

void HexmovrDeviceCollection::read_all_advanced_params_all() {
    read_advanced_param_all(AdvancedParam::TRAPEZOID_ACCELERATION);
    read_advanced_param_all(AdvancedParam::TRAPEZOID_DECELERATION);
    read_advanced_param_all(AdvancedParam::POSITION_FILTER_BANDWIDTH);
    read_advanced_param_all(AdvancedParam::POSITION_FILTER_INERTIA);
    read_advanced_param_all(AdvancedParam::POSITION_FILTER_FEEDFORWARD_CURRENT);
}

void HexmovrDeviceCollection::write_advanced_param_one(int i, AdvancedParam param, double value) {
    auto device = devices_.at(i);
    send_command_to_device(device, CanPacketEncoder::create_write_advanced_param_command(
                                       device->get_motor(), param, value));
}

void HexmovrDeviceCollection::write_advanced_param_all(AdvancedParam param,
                                                       const std::vector<double>& values) {
    validate_count(devices_.size(), values.size(), "advanced parameter value");
    for (size_t i = 0; i < values.size(); ++i) {
        write_advanced_param_one(static_cast<int>(i), param, values[i]);
    }
}

void HexmovrDeviceCollection::read_status_one(int i) {
    auto device = devices_.at(i);
    send_command_to_device(device,
                           CanPacketEncoder::create_read_status_command(device->get_motor()));
}

void HexmovrDeviceCollection::read_status_all() {
    for (auto& device : devices_) {
        send_command_to_device(device,
                               CanPacketEncoder::create_read_status_command(device->get_motor()));
    }
}

void HexmovrDeviceCollection::read_fast_state_one(int i) {
    auto device = devices_.at(i);
    send_command_to_device(device,
                           CanPacketEncoder::create_read_fast_state_command(device->get_motor()));
}

void HexmovrDeviceCollection::read_fast_state_all() {
    for (auto& device : devices_) {
        send_command_to_device(
            device, CanPacketEncoder::create_read_fast_state_command(device->get_motor()));
    }
}

void HexmovrDeviceCollection::read_can_timeout_one(int i) {
    auto device = devices_.at(i);
    send_command_to_device(device,
                           CanPacketEncoder::create_read_can_timeout_command(device->get_motor()));
}

void HexmovrDeviceCollection::read_can_timeout_all() {
    for (auto& device : devices_) {
        send_command_to_device(
            device, CanPacketEncoder::create_read_can_timeout_command(device->get_motor()));
    }
}

void HexmovrDeviceCollection::write_can_timeout_one(int i, const CANTimeoutParam& timeout_param) {
    auto device = devices_.at(i);
    send_command_to_device(device, CanPacketEncoder::create_write_can_timeout_command(
                                       device->get_motor(), timeout_param));
}

void HexmovrDeviceCollection::write_can_timeout_all(
    const std::vector<CANTimeoutParam>& timeout_params) {
    validate_count(devices_.size(), timeout_params.size(), "CAN timeout parameter");
    for (size_t i = 0; i < timeout_params.size(); ++i) {
        write_can_timeout_one(static_cast<int>(i), timeout_params[i]);
    }
}

void HexmovrDeviceCollection::brake_control_one(int i, BrakeCommand command) {
    auto device = devices_.at(i);
    send_command_to_device(
        device, CanPacketEncoder::create_brake_control_command(device->get_motor(), command));
}

void HexmovrDeviceCollection::brake_control_all(BrakeCommand command) {
    for (size_t i = 0; i < devices_.size(); ++i) {
        brake_control_one(static_cast<int>(i), command);
    }
}

void HexmovrDeviceCollection::read_brake_state_one(int i) {
    brake_control_one(i, BrakeCommand::READ);
}

void HexmovrDeviceCollection::read_brake_state_all() { brake_control_all(BrakeCommand::READ); }

void HexmovrDeviceCollection::current_control_one(int i, double current_a) {
    auto device = devices_.at(i);
    send_command_to_device(
        device, CanPacketEncoder::create_current_control_command(device->get_motor(), current_a));
}

void HexmovrDeviceCollection::current_control_all(const std::vector<double>& currents_a) {
    validate_count(devices_.size(), currents_a.size(), "current");
    for (size_t i = 0; i < currents_a.size(); ++i) {
        current_control_one(static_cast<int>(i), currents_a[i]);
    }
}

void HexmovrDeviceCollection::velocity_control_one(int i, double velocity_rad_s) {
    auto device = devices_.at(i);
    send_command_to_device(device, CanPacketEncoder::create_velocity_control_command(
                                       device->get_motor(), velocity_rad_s));
}

void HexmovrDeviceCollection::velocity_control_all(const std::vector<double>& velocities_rad_s) {
    validate_count(devices_.size(), velocities_rad_s.size(), "velocity");
    for (size_t i = 0; i < velocities_rad_s.size(); ++i) {
        velocity_control_one(static_cast<int>(i), velocities_rad_s[i]);
    }
}

void HexmovrDeviceCollection::absolute_position_control_one(int i, double position_rad) {
    auto device = devices_.at(i);
    send_command_to_device(device, CanPacketEncoder::create_absolute_position_command(
                                       device->get_motor(), position_rad));
}

void HexmovrDeviceCollection::absolute_position_control_all(
    const std::vector<double>& positions_rad) {
    validate_count(devices_.size(), positions_rad.size(), "absolute position");
    for (size_t i = 0; i < positions_rad.size(); ++i) {
        absolute_position_control_one(static_cast<int>(i), positions_rad[i]);
    }
}

void HexmovrDeviceCollection::relative_position_control_one(int i, double position_rad) {
    auto device = devices_.at(i);
    send_command_to_device(device, CanPacketEncoder::create_relative_position_command(
                                       device->get_motor(), position_rad));
}

void HexmovrDeviceCollection::relative_position_control_all(
    const std::vector<double>& positions_rad) {
    validate_count(devices_.size(), positions_rad.size(), "relative position");
    for (size_t i = 0; i < positions_rad.size(); ++i) {
        relative_position_control_one(static_cast<int>(i), positions_rad[i]);
    }
}

void HexmovrDeviceCollection::trapezoid_position_control_one(int i, PositionType type,
                                                             double position_rad) {
    auto device = devices_.at(i);
    send_command_to_device(device, CanPacketEncoder::create_trapezoid_position_command(
                                       device->get_motor(), type, position_rad));
}

void HexmovrDeviceCollection::position_filter_control_one(int i, PositionType type,
                                                          double position_rad) {
    auto device = devices_.at(i);
    send_command_to_device(device, CanPacketEncoder::create_position_filter_command(
                                       device->get_motor(), type, position_rad));
}

void HexmovrDeviceCollection::mit_control_one(int i, const MITParam& mit_param) {
    auto device = devices_.at(i);
    send_command_to_device(
        device, CanPacketEncoder::create_mit_control_command(device->get_motor(), mit_param));
}

void HexmovrDeviceCollection::mit_control_all(const std::vector<MITParam>& mit_params) {
    validate_count(devices_.size(), mit_params.size(), "MIT parameter");
    for (size_t i = 0; i < mit_params.size(); ++i) {
        mit_control_one(static_cast<int>(i), mit_params[i]);
    }
}

std::vector<Motor> HexmovrDeviceCollection::get_motors() const { return motors_; }

Motor HexmovrDeviceCollection::get_motor(int i) const { return motors_.at(i); }

void HexmovrDeviceCollection::send_command_to_device(std::shared_ptr<HexmovrCANDevice> device,
                                                     const CANPacket& packet) {
    if (can_socket_.is_canfd_enabled()) {
        canfd_frame frame = device->create_canfd_frame(packet.send_can_id, packet.data);
        can_socket_.write_canfd_frame(frame);
    } else {
        can_frame frame = device->create_can_frame(packet.send_can_id, packet.data);
        can_socket_.write_can_frame(frame);
    }
}

}  // namespace openarm::hexmovr_motor
