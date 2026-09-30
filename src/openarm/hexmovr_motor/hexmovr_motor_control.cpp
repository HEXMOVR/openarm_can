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

#include <algorithm>
#include <cmath>
#include <cstring>
#include <openarm/hexmovr_motor/hexmovr_motor_control.hpp>

namespace openarm::hexmovr_motor {
namespace {
constexpr double TWO_PI = 6.28318530717958647692;
constexpr double RPM_TO_RAD_S = TWO_PI / 60.0;
constexpr double RAD_S_TO_RPM = 60.0 / TWO_PI;

int32_t rad_to_count(double rad) {
    return static_cast<int32_t>(std::lround(rad * COUNTS_PER_REVOLUTION / TWO_PI));
}

double count_to_rad(int32_t count) {
    return static_cast<double>(count) * TWO_PI / COUNTS_PER_REVOLUTION;
}
}  // namespace

CANPacket CanPacketEncoder::create_read_version_command(const Motor& motor) {
    return create_simple_command(motor, Command::READ_VERSION);
}

CANPacket CanPacketEncoder::create_read_current_command(const Motor& motor) {
    return create_simple_command(motor, Command::READ_CURRENT);
}

CANPacket CanPacketEncoder::create_read_velocity_command(const Motor& motor) {
    return create_simple_command(motor, Command::READ_VELOCITY);
}

CANPacket CanPacketEncoder::create_read_position_command(const Motor& motor) {
    return create_simple_command(motor, Command::READ_POSITION);
}

CANPacket CanPacketEncoder::create_read_status_command(const Motor& motor) {
    return create_simple_command(motor, Command::READ_STATUS);
}

CANPacket CanPacketEncoder::create_read_fast_state_command(const Motor& motor) {
    return create_simple_command(motor, Command::READ_FAST_STATE);
}

CANPacket CanPacketEncoder::create_read_can_timeout_command(const Motor& motor) {
    return create_simple_command(motor, Command::CAN_TIMEOUT);
}

CANPacket CanPacketEncoder::create_write_can_timeout_command(
    const Motor& motor, const CANTimeoutParam& timeout_param) {
    std::vector<uint8_t> data = {static_cast<uint8_t>(Command::CAN_TIMEOUT),
                                 static_cast<uint8_t>(timeout_param.enabled ? 0x01 : 0x00)};
    append_uint16_le(data, timeout_param.timeout_ms);
    data.push_back(timeout_param.action_flags);
    return {host_command_id(motor.get_send_can_id()), data};
}

CANPacket CanPacketEncoder::create_brake_control_command(const Motor& motor, BrakeCommand command) {
    return {host_command_id(motor.get_send_can_id()),
            {static_cast<uint8_t>(Command::BRAKE_CONTROL), static_cast<uint8_t>(command)}};
}

CANPacket CanPacketEncoder::create_read_motor_param_command(const Motor& motor) {
    return create_simple_command(motor, Command::READ_MOTOR_PARAM);
}

CANPacket CanPacketEncoder::create_read_control_param_command(const Motor& motor,
                                                              ControlParam param) {
    return create_simple_command(motor, static_cast<Command>(param));
}

CANPacket CanPacketEncoder::create_write_control_param_command(const Motor& motor, ControlParam param,
                                                               double value) {
    std::vector<uint8_t> data = {static_cast<uint8_t>(param)};
    switch (param) {
        case ControlParam::POSITION_MAX_SPEED:
        case ControlParam::VELOCITY_ACCELERATION:
            append_uint32_le(data, static_cast<uint32_t>(std::lround(value * RAD_S_TO_RPM * 100.0)));
            break;
        case ControlParam::MAX_Q_CURRENT:
        case ControlParam::CURRENT_SLOPE:
            append_uint32_le(data, static_cast<uint32_t>(std::lround(value * 1000.0)));
            break;
        case ControlParam::POSITION_KP:
        case ControlParam::POSITION_KI:
        case ControlParam::VELOCITY_KP:
        case ControlParam::VELOCITY_KI:
            append_float_le(data, static_cast<float>(value));
            break;
    }
    return {host_command_id(motor.get_send_can_id()), data};
}

CANPacket CanPacketEncoder::create_read_device_address_command(const Motor& motor) {
    return create_simple_command(motor, Command::DEVICE_ADDRESS);
}

CANPacket CanPacketEncoder::create_write_device_address_command(const Motor& motor,
                                                                uint8_t device_address) {
    return {host_command_id(motor.get_send_can_id()),
            {static_cast<uint8_t>(Command::DEVICE_ADDRESS), device_address}};
}

CANPacket CanPacketEncoder::create_read_advanced_param_command(const Motor& motor,
                                                               AdvancedParam param) {
    return create_simple_command(motor, static_cast<Command>(param));
}

CANPacket CanPacketEncoder::create_write_advanced_param_command(const Motor& motor,
                                                                AdvancedParam param, double value) {
    std::vector<uint8_t> data = {static_cast<uint8_t>(param)};
    switch (param) {
        case AdvancedParam::TRAPEZOID_ACCELERATION:
        case AdvancedParam::TRAPEZOID_DECELERATION:
            append_uint32_le(data, static_cast<uint32_t>(std::lround(value * RAD_S_TO_RPM * 100.0)));
            break;
        case AdvancedParam::POSITION_FILTER_BANDWIDTH:
            append_uint16_le(data, static_cast<uint16_t>(std::lround(value)));
            break;
        case AdvancedParam::POSITION_FILTER_INERTIA:
            append_float_le(data, static_cast<float>(value));
            break;
        case AdvancedParam::POSITION_FILTER_FEEDFORWARD_CURRENT:
            append_uint32_le(data, static_cast<uint32_t>(std::lround(value * 1000.0)));
            break;
    }
    return {host_command_id(motor.get_send_can_id()), data};
}

CANPacket CanPacketEncoder::create_clear_error_command(const Motor& motor) {
    return create_simple_command(motor, Command::CLEAR_ERROR);
}

CANPacket CanPacketEncoder::create_set_zero_command(const Motor& motor) {
    return create_simple_command(motor, Command::SET_ZERO);
}

CANPacket CanPacketEncoder::create_free_motor_command(const Motor& motor) {
    return create_simple_command(motor, Command::FREE_MOTOR);
}

CANPacket CanPacketEncoder::create_current_control_command(const Motor& motor, double current_a) {
    std::vector<uint8_t> data = {static_cast<uint8_t>(Command::CURRENT_CONTROL)};
    append_int32_le(data, static_cast<int32_t>(std::lround(current_a * 1000.0)));
    return {host_command_id(motor.get_send_can_id()), data};
}

CANPacket CanPacketEncoder::create_velocity_control_command(const Motor& motor,
                                                            double velocity_rad_s) {
    std::vector<uint8_t> data = {static_cast<uint8_t>(Command::VELOCITY_CONTROL)};
    double rpm = velocity_rad_s * RAD_S_TO_RPM;
    append_int32_le(data, static_cast<int32_t>(std::lround(rpm * 100.0)));
    return {host_command_id(motor.get_send_can_id()), data};
}

CANPacket CanPacketEncoder::create_absolute_position_command(const Motor& motor,
                                                             double position_rad) {
    std::vector<uint8_t> data = {static_cast<uint8_t>(Command::ABSOLUTE_POSITION_CONTROL)};
    append_int32_le(data, rad_to_count(position_rad));
    return {host_command_id(motor.get_send_can_id()), data};
}

CANPacket CanPacketEncoder::create_relative_position_command(const Motor& motor,
                                                             double position_rad) {
    std::vector<uint8_t> data = {static_cast<uint8_t>(Command::RELATIVE_POSITION_CONTROL)};
    append_int32_le(data, rad_to_count(position_rad));
    return {host_command_id(motor.get_send_can_id()), data};
}

CANPacket CanPacketEncoder::create_return_to_zero_command(const Motor& motor) {
    return create_simple_command(motor, Command::RETURN_TO_ZERO);
}

CANPacket CanPacketEncoder::create_trapezoid_position_command(const Motor& motor, PositionType type,
                                                              double position_rad) {
    std::vector<uint8_t> data = {static_cast<uint8_t>(Command::TRAPEZOID_POSITION_CONTROL),
                                 static_cast<uint8_t>(type)};
    append_int32_le(data, rad_to_count(position_rad));
    return {host_command_id(motor.get_send_can_id()), data};
}

CANPacket CanPacketEncoder::create_position_filter_command(const Motor& motor, PositionType type,
                                                           double position_rad) {
    std::vector<uint8_t> data = {static_cast<uint8_t>(Command::POSITION_FILTER_CONTROL),
                                 static_cast<uint8_t>(type)};
    append_int32_le(data, rad_to_count(position_rad));
    return {host_command_id(motor.get_send_can_id()), data};
}

CANPacket CanPacketEncoder::create_read_mit_limits_command(const Motor& motor) {
    return create_simple_command(motor, Command::MIT_LIMITS);
}

CANPacket CanPacketEncoder::create_write_mit_limits_command(const Motor& motor,
                                                            const MITLimits& limits) {
    std::vector<uint8_t> data = {static_cast<uint8_t>(Command::MIT_LIMITS)};
    append_uint16_le(data, static_cast<uint16_t>(std::lround(limits.position_max_rad / 0.1)));
    append_uint16_le(data, static_cast<uint16_t>(std::lround(limits.velocity_max_rad_s / 0.01)));
    append_uint16_le(data, static_cast<uint16_t>(std::lround(limits.torque_max_nm / 0.01)));
    return {host_command_id(motor.get_send_can_id()), data};
}

CANPacket CanPacketEncoder::create_read_mit_state_command(const Motor& motor) {
    return create_simple_command(motor, Command::MIT_STATE);
}

CANPacket CanPacketEncoder::create_mit_control_command(const Motor& motor,
                                                       const MITParam& mit_param) {
    const auto& limits = motor.get_mit_limits();
    uint16_t q_uint =
        double_to_uint(mit_param.q, -limits.position_max_rad, limits.position_max_rad, 16);
    uint16_t dq_uint =
        double_to_uint(mit_param.dq, -limits.velocity_max_rad_s, limits.velocity_max_rad_s, 12);
    uint16_t kp_uint = double_to_uint(mit_param.kp, 0.0, 500.0, 12);
    uint16_t kd_uint = double_to_uint(mit_param.kd, 0.0, 5.0, 12);
    uint16_t tau_uint =
        double_to_uint(mit_param.tau, -limits.torque_max_nm, limits.torque_max_nm, 12);

    return {mit_command_id(motor.get_send_can_id()),
            {static_cast<uint8_t>((q_uint >> 8) & 0xFF),
             static_cast<uint8_t>(q_uint & 0xFF),
             static_cast<uint8_t>((dq_uint >> 4) & 0xFF),
             static_cast<uint8_t>(((dq_uint & 0xF) << 4) | ((kp_uint >> 8) & 0xF)),
             static_cast<uint8_t>(kp_uint & 0xFF),
             static_cast<uint8_t>((kd_uint >> 4) & 0xFF),
             static_cast<uint8_t>(((kd_uint & 0xF) << 4) | ((tau_uint >> 8) & 0xF)),
             static_cast<uint8_t>(tau_uint & 0xFF)}};
}

CANPacket CanPacketEncoder::create_simple_command(const Motor& motor, Command command) {
    return {host_command_id(motor.get_send_can_id()), {static_cast<uint8_t>(command)}};
}

uint32_t CanPacketEncoder::host_command_id(uint32_t send_can_id) {
    if (send_can_id == BROADCAST_ADDRESS || send_can_id == COMMON_ADDRESS) {
        return send_can_id;
    }
    return HOST_COMMAND_OFFSET | send_can_id;
}

uint32_t CanPacketEncoder::mit_command_id(uint32_t send_can_id) {
    return MIT_COMMAND_OFFSET | host_command_id(send_can_id);
}

void CanPacketEncoder::append_int32_le(std::vector<uint8_t>& data, int32_t value) {
    auto raw = static_cast<uint32_t>(value);
    data.push_back(static_cast<uint8_t>(raw & 0xFF));
    data.push_back(static_cast<uint8_t>((raw >> 8) & 0xFF));
    data.push_back(static_cast<uint8_t>((raw >> 16) & 0xFF));
    data.push_back(static_cast<uint8_t>((raw >> 24) & 0xFF));
}

void CanPacketEncoder::append_uint16_le(std::vector<uint8_t>& data, uint16_t value) {
    data.push_back(static_cast<uint8_t>(value & 0xFF));
    data.push_back(static_cast<uint8_t>((value >> 8) & 0xFF));
}

void CanPacketEncoder::append_uint32_le(std::vector<uint8_t>& data, uint32_t value) {
    data.push_back(static_cast<uint8_t>(value & 0xFF));
    data.push_back(static_cast<uint8_t>((value >> 8) & 0xFF));
    data.push_back(static_cast<uint8_t>((value >> 16) & 0xFF));
    data.push_back(static_cast<uint8_t>((value >> 24) & 0xFF));
}

void CanPacketEncoder::append_float_le(std::vector<uint8_t>& data, float value) {
    uint32_t raw;
    std::memcpy(&raw, &value, sizeof(raw));
    append_uint32_le(data, raw);
}

uint16_t CanPacketEncoder::double_to_uint(double value, double min, double max, int bits) {
    value = limit_min_max(value, min, max);
    double span = max - min;
    double normalized = (value - min) / span;
    return static_cast<uint16_t>(normalized * ((1 << bits) - 1));
}

double CanPacketEncoder::limit_min_max(double value, double min, double max) {
    return std::max(min, std::min(value, max));
}

StatusResult CanPacketDecoder::parse_packet(const Motor& motor, const std::vector<uint8_t>& data) {
    if (data.empty()) return {{}, false};

    MotorState state = motor.get_state();
    StatusResult result;
    switch (static_cast<Command>(data[0])) {
        case Command::READ_VERSION:
            result = parse_version_data(data);
            if (!result.valid) return result;
            state.boot_version = result.state.boot_version;
            state.software_version = result.state.software_version;
            state.hardware_version = result.state.hardware_version;
            state.can_protocol_version = result.state.can_protocol_version;
            state.valid = true;
            return {state, true};
        case Command::READ_CURRENT:
        case Command::CURRENT_CONTROL:
            result = parse_current_data(data);
            if (!result.valid) return result;
            state.q_current_a = result.state.q_current_a;
            state.valid = true;
            return {state, true};
        case Command::READ_VELOCITY:
        case Command::VELOCITY_CONTROL:
            result = parse_velocity_data(data);
            if (!result.valid) return result;
            state.velocity_rad_s = result.state.velocity_rad_s;
            state.valid = true;
            return {state, true};
        case Command::CAN_TIMEOUT:
            result = parse_can_timeout_data(data);
            if (!result.valid) return result;
            state.can_timeout_enabled = result.state.can_timeout_enabled;
            state.can_timeout_ms = result.state.can_timeout_ms;
            state.can_timeout_action_flags = result.state.can_timeout_action_flags;
            state.valid = true;
            return {state, true};
        case Command::BRAKE_CONTROL:
            result = parse_brake_data(data);
            if (!result.valid) return result;
            state.brake_state = result.state.brake_state;
            state.valid = true;
            return {state, true};
        case Command::READ_MOTOR_PARAM:
            result = parse_motor_param_data(data);
            if (!result.valid) return result;
            state.torque_constant_nm_per_a = result.state.torque_constant_nm_per_a;
            state.valid = true;
            return {state, true};
        case static_cast<Command>(ControlParam::POSITION_MAX_SPEED):
        case static_cast<Command>(ControlParam::MAX_Q_CURRENT):
        case static_cast<Command>(ControlParam::CURRENT_SLOPE):
        case static_cast<Command>(ControlParam::VELOCITY_ACCELERATION):
        case static_cast<Command>(ControlParam::POSITION_KP):
        case static_cast<Command>(ControlParam::POSITION_KI):
        case static_cast<Command>(ControlParam::VELOCITY_KP):
        case static_cast<Command>(ControlParam::VELOCITY_KI): {
            auto param = static_cast<ControlParam>(data[0]);
            result = parse_control_param_data(param, data);
            if (!result.valid) return result;
            switch (param) {
                case ControlParam::POSITION_MAX_SPEED:
                    state.position_max_speed_rad_s = result.state.position_max_speed_rad_s;
                    break;
                case ControlParam::MAX_Q_CURRENT:
                    state.max_q_current_a = result.state.max_q_current_a;
                    break;
                case ControlParam::CURRENT_SLOPE:
                    state.current_slope_a_s = result.state.current_slope_a_s;
                    break;
                case ControlParam::VELOCITY_ACCELERATION:
                    state.velocity_acceleration_rad_s2 =
                        result.state.velocity_acceleration_rad_s2;
                    break;
                case ControlParam::POSITION_KP:
                    state.position_kp = result.state.position_kp;
                    break;
                case ControlParam::POSITION_KI:
                    state.position_ki = result.state.position_ki;
                    break;
                case ControlParam::VELOCITY_KP:
                    state.velocity_kp = result.state.velocity_kp;
                    break;
                case ControlParam::VELOCITY_KI:
                    state.velocity_ki = result.state.velocity_ki;
                    break;
            }
            state.valid = true;
            return {state, true};
        }
        case Command::DEVICE_ADDRESS:
            result = parse_device_address_data(data);
            if (!result.valid) return result;
            state.configured_device_address = result.state.configured_device_address;
            state.valid = true;
            return {state, true};
        case Command::TRAPEZOID_ACCELERATION:
        case Command::TRAPEZOID_DECELERATION:
        case Command::POSITION_FILTER_BANDWIDTH:
        case Command::POSITION_FILTER_INERTIA:
        case Command::POSITION_FILTER_FEEDFORWARD_CURRENT: {
            auto param = static_cast<AdvancedParam>(data[0]);
            result = parse_advanced_param_data(param, data);
            if (!result.valid) return result;
            switch (param) {
                case AdvancedParam::TRAPEZOID_ACCELERATION:
                    state.trapezoid_acceleration_rad_s2 =
                        result.state.trapezoid_acceleration_rad_s2;
                    break;
                case AdvancedParam::TRAPEZOID_DECELERATION:
                    state.trapezoid_deceleration_rad_s2 =
                        result.state.trapezoid_deceleration_rad_s2;
                    break;
                case AdvancedParam::POSITION_FILTER_BANDWIDTH:
                    state.position_filter_bandwidth_hz = result.state.position_filter_bandwidth_hz;
                    break;
                case AdvancedParam::POSITION_FILTER_INERTIA:
                    state.position_filter_inertia_nm_per_turn_s2 =
                        result.state.position_filter_inertia_nm_per_turn_s2;
                    break;
                case AdvancedParam::POSITION_FILTER_FEEDFORWARD_CURRENT:
                    state.position_filter_feedforward_current_a =
                        result.state.position_filter_feedforward_current_a;
                    break;
            }
            state.valid = true;
            return {state, true};
        }
        case Command::READ_STATUS:
        case Command::FREE_MOTOR:
            result = parse_status_data(data);
            if (!result.valid) return result;
            state.bus_voltage_v = result.state.bus_voltage_v;
            state.bus_current_a = result.state.bus_current_a;
            state.temperature_c = result.state.temperature_c;
            state.run_mode = result.state.run_mode;
            state.fault_code = result.state.fault_code;
            state.valid = true;
            return {state, true};
        case Command::READ_FAST_STATE:
            result = parse_fast_state_data(data);
            if (!result.valid) return result;
            state.temperature_c = result.state.temperature_c;
            state.q_current_a = result.state.q_current_a;
            state.velocity_rad_s = result.state.velocity_rad_s;
            state.position_rad = result.state.position_rad;
            state.valid = true;
            return {state, true};
        case Command::READ_POSITION:
        case Command::ABSOLUTE_POSITION_CONTROL:
        case Command::RELATIVE_POSITION_CONTROL:
        case Command::RETURN_TO_ZERO:
        case Command::TRAPEZOID_POSITION_CONTROL:
        case Command::POSITION_FILTER_CONTROL:
            result = parse_position_data(data);
            if (!result.valid) return result;
            state.position_rad = result.state.position_rad;
            state.valid = true;
            return {state, true};
        case Command::MIT_LIMITS:
            result = parse_mit_limits_data(data);
            if (!result.valid) return result;
            state.valid = true;
            return {state, true};
        case Command::MIT_STATE:
            result = parse_mit_state_data(motor, data);
            if (!result.valid) return result;
            state.position_rad = result.state.position_rad;
            state.velocity_rad_s = result.state.velocity_rad_s;
            state.torque_nm = result.state.torque_nm;
            state.in_mit_mode = result.state.in_mit_mode;
            state.fault_code = result.state.fault_code;
            state.valid = true;
            return {state, true};
        default:
            return {{}, false};
    }
}

StatusResult CanPacketDecoder::parse_version_data(const std::vector<uint8_t>& data) {
    if (data.size() < 8) return {{}, false};
    MotorState state;
    state.boot_version = read_uint16_le(data, 1);
    state.software_version = read_uint16_le(data, 3);
    state.hardware_version = read_uint16_le(data, 5);
    state.can_protocol_version = data[7];
    state.valid = true;
    return {state, true};
}

StatusResult CanPacketDecoder::parse_current_data(const std::vector<uint8_t>& data) {
    if (data.size() < 5) return {{}, false};
    MotorState state;
    state.q_current_a = static_cast<double>(read_int32_le(data, 1)) * 0.001;
    state.valid = true;
    return {state, true};
}

StatusResult CanPacketDecoder::parse_velocity_data(const std::vector<uint8_t>& data) {
    if (data.size() < 5) return {{}, false};
    MotorState state;
    state.velocity_rad_s = static_cast<double>(read_int32_le(data, 1)) * 0.01 * RPM_TO_RAD_S;
    state.valid = true;
    return {state, true};
}

StatusResult CanPacketDecoder::parse_can_timeout_data(const std::vector<uint8_t>& data) {
    if (data.size() < 5) return {{}, false};
    MotorState state;
    state.can_timeout_enabled = data[1] != 0;
    state.can_timeout_ms = read_uint16_le(data, 2);
    state.can_timeout_action_flags = data[4];
    state.valid = true;
    return {state, true};
}

StatusResult CanPacketDecoder::parse_brake_data(const std::vector<uint8_t>& data) {
    if (data.size() < 2) return {{}, false};
    MotorState state;
    state.brake_state = data[1] == static_cast<uint8_t>(BrakeState::CLOSED) ? BrakeState::CLOSED
                                                                            : BrakeState::OPEN;
    state.valid = true;
    return {state, true};
}

StatusResult CanPacketDecoder::parse_motor_param_data(const std::vector<uint8_t>& data) {
    if (data.size() < 7) return {{}, false};
    MotorState state;
    state.torque_constant_nm_per_a = read_float_le(data, 2);
    state.valid = true;
    return {state, true};
}

StatusResult CanPacketDecoder::parse_control_param_data(ControlParam param,
                                                        const std::vector<uint8_t>& data) {
    if (data.size() < 5) return {{}, false};
    MotorState state;
    switch (param) {
        case ControlParam::POSITION_MAX_SPEED:
            state.position_max_speed_rad_s =
                static_cast<double>(read_uint32_le(data, 1)) * 0.01 * RPM_TO_RAD_S;
            break;
        case ControlParam::MAX_Q_CURRENT:
            state.max_q_current_a = static_cast<double>(read_uint32_le(data, 1)) * 0.001;
            break;
        case ControlParam::CURRENT_SLOPE:
            state.current_slope_a_s = static_cast<double>(read_uint32_le(data, 1)) * 0.001;
            break;
        case ControlParam::VELOCITY_ACCELERATION:
            state.velocity_acceleration_rad_s2 =
                static_cast<double>(read_uint32_le(data, 1)) * 0.01 * RPM_TO_RAD_S;
            break;
        case ControlParam::POSITION_KP:
            state.position_kp = read_float_le(data, 1);
            break;
        case ControlParam::POSITION_KI:
            state.position_ki = read_float_le(data, 1);
            break;
        case ControlParam::VELOCITY_KP:
            state.velocity_kp = read_float_le(data, 1);
            break;
        case ControlParam::VELOCITY_KI:
            state.velocity_ki = read_float_le(data, 1);
            break;
    }
    state.valid = true;
    return {state, true};
}

StatusResult CanPacketDecoder::parse_device_address_data(const std::vector<uint8_t>& data) {
    if (data.size() < 2) return {{}, false};
    MotorState state;
    state.configured_device_address = data[1];
    state.valid = true;
    return {state, true};
}

StatusResult CanPacketDecoder::parse_advanced_param_data(AdvancedParam param,
                                                         const std::vector<uint8_t>& data) {
    MotorState state;
    switch (param) {
        case AdvancedParam::TRAPEZOID_ACCELERATION:
            if (data.size() < 5) return {{}, false};
            state.trapezoid_acceleration_rad_s2 =
                static_cast<double>(read_uint32_le(data, 1)) * 0.01 * RPM_TO_RAD_S;
            break;
        case AdvancedParam::TRAPEZOID_DECELERATION:
            if (data.size() < 5) return {{}, false};
            state.trapezoid_deceleration_rad_s2 =
                static_cast<double>(read_uint32_le(data, 1)) * 0.01 * RPM_TO_RAD_S;
            break;
        case AdvancedParam::POSITION_FILTER_BANDWIDTH:
            if (data.size() < 3) return {{}, false};
            state.position_filter_bandwidth_hz = read_uint16_le(data, 1);
            break;
        case AdvancedParam::POSITION_FILTER_INERTIA:
            if (data.size() < 5) return {{}, false};
            state.position_filter_inertia_nm_per_turn_s2 = read_float_le(data, 1);
            break;
        case AdvancedParam::POSITION_FILTER_FEEDFORWARD_CURRENT:
            if (data.size() < 5) return {{}, false};
            state.position_filter_feedforward_current_a =
                static_cast<double>(read_uint32_le(data, 1)) * 0.001;
            break;
    }
    state.valid = true;
    return {state, true};
}

StatusResult CanPacketDecoder::parse_status_data(const std::vector<uint8_t>& data) {
    if (data.size() < 8) return {{}, false};
    MotorState state;
    state.bus_voltage_v = static_cast<double>(read_uint16_le(data, 1)) * 0.01;
    state.bus_current_a = static_cast<double>(read_uint16_le(data, 3)) * 0.01;
    state.temperature_c = static_cast<int>(data[5]);
    state.run_mode = static_cast<RunMode>(data[6]);
    state.fault_code = data[7];
    state.valid = true;
    return {state, true};
}

StatusResult CanPacketDecoder::parse_fast_state_data(const std::vector<uint8_t>& data) {
    if (data.size() < 8) return {{}, false};
    MotorState state;
    state.temperature_c = static_cast<int>(data[1]);
    state.q_current_a = static_cast<double>(read_int16_le(data, 2)) * 0.001;
    state.velocity_rad_s = static_cast<double>(read_int16_le(data, 4)) * 0.01 * RPM_TO_RAD_S;
    state.position_rad = count_to_rad(read_uint16_le(data, 6));
    state.valid = true;
    return {state, true};
}

StatusResult CanPacketDecoder::parse_position_data(const std::vector<uint8_t>& data) {
    if (data.size() < 7) return {{}, false};
    MotorState state;
    state.position_rad = count_to_rad(read_int32_le(data, 3));
    state.valid = true;
    return {state, true};
}

StatusResult CanPacketDecoder::parse_mit_limits_data(const std::vector<uint8_t>& data) {
    if (data.size() < 7) return {{}, false};
    MotorState state;
    state.valid = true;
    return {state, true};
}

StatusResult CanPacketDecoder::parse_mit_state_data(const Motor& motor,
                                                    const std::vector<uint8_t>& data) {
    if (data.size() < 7) return {{}, false};
    const auto& limits = motor.get_mit_limits();
    uint16_t q_uint = (static_cast<uint16_t>(data[1]) << 8) | data[2];
    uint16_t dq_uint =
        (static_cast<uint16_t>(data[3]) << 4) | (static_cast<uint16_t>(data[4]) >> 4);
    uint16_t tau_uint = (static_cast<uint16_t>(data[4] & 0xF) << 8) | data[5];

    MotorState state;
    state.position_rad =
        uint_to_double(q_uint, -limits.position_max_rad, limits.position_max_rad, 16);
    state.velocity_rad_s =
        uint_to_double(dq_uint, -limits.velocity_max_rad_s, limits.velocity_max_rad_s, 12);
    state.torque_nm = uint_to_double(tau_uint, -limits.torque_max_nm, limits.torque_max_nm, 12);
    state.in_mit_mode = (data[6] & 0x01) != 0;
    state.fault_code = (data[6] & 0x02) != 0 ? 1 : 0;
    state.valid = true;
    return {state, true};
}

uint16_t CanPacketDecoder::read_uint16_le(const std::vector<uint8_t>& data, size_t offset) {
    return static_cast<uint16_t>(data[offset]) |
           (static_cast<uint16_t>(data[offset + 1]) << 8);
}

uint32_t CanPacketDecoder::read_uint32_le(const std::vector<uint8_t>& data, size_t offset) {
    return static_cast<uint32_t>(data[offset]) |
           (static_cast<uint32_t>(data[offset + 1]) << 8) |
           (static_cast<uint32_t>(data[offset + 2]) << 16) |
           (static_cast<uint32_t>(data[offset + 3]) << 24);
}

int16_t CanPacketDecoder::read_int16_le(const std::vector<uint8_t>& data, size_t offset) {
    return static_cast<int16_t>(read_uint16_le(data, offset));
}

int32_t CanPacketDecoder::read_int32_le(const std::vector<uint8_t>& data, size_t offset) {
    uint32_t raw = read_uint32_le(data, offset);
    return static_cast<int32_t>(raw);
}

float CanPacketDecoder::read_float_le(const std::vector<uint8_t>& data, size_t offset) {
    uint32_t raw = read_uint32_le(data, offset);
    float value;
    std::memcpy(&value, &raw, sizeof(value));
    return value;
}

double CanPacketDecoder::uint_to_double(uint16_t value, double min, double max, int bits) {
    double span = max - min;
    double normalized = static_cast<double>(value) / ((1 << bits) - 1);
    return normalized * span + min;
}

}  // namespace openarm::hexmovr_motor
