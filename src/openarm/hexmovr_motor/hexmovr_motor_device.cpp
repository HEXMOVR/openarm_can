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

#include <cstring>
#include <iostream>
#include <openarm/hexmovr_motor/hexmovr_motor_device.hpp>

namespace openarm::hexmovr_motor {
namespace {

uint16_t read_uint16_le(const std::vector<uint8_t>& data, size_t offset) {
    return static_cast<uint16_t>(data[offset]) |
           (static_cast<uint16_t>(data[offset + 1]) << 8);
}

void update_mit_limits_from_data(Motor& motor, const std::vector<uint8_t>& data) {
    if (data.size() < 7 || data[0] != static_cast<uint8_t>(Command::MIT_LIMITS)) return;

    MITLimits limits;
    limits.position_max_rad = static_cast<double>(read_uint16_le(data, 1)) * 0.1;
    limits.velocity_max_rad_s = static_cast<double>(read_uint16_le(data, 3)) * 0.01;
    limits.torque_max_nm = static_cast<double>(read_uint16_le(data, 5)) * 0.01;
    motor.set_mit_limits(limits);
}

}  // namespace

HexmovrCANDevice::HexmovrCANDevice(Motor& motor, canid_t recv_can_mask, bool use_fd)
    : canbus::CANDevice(motor.get_send_can_id(), motor.get_recv_can_id(), recv_can_mask, use_fd),
      motor_(motor),
      use_fd_(use_fd) {}

void HexmovrCANDevice::callback(const can_frame& frame) {
    if (use_fd_) {
        std::cerr << "WARNING: WRONG CALLBACK FUNCTION" << std::endl;
        return;
    }
    auto data = get_data_from_frame(frame);
    auto result = CanPacketDecoder::parse_packet(motor_, data);
    if (frame.can_id == motor_.get_recv_can_id() && result.valid) {
        update_mit_limits_from_data(motor_, data);
        motor_.update_state(result.state);
    }
}

void HexmovrCANDevice::callback(const canfd_frame& frame) {
    if (!use_fd_) {
        std::cerr << "WARNING: CANFD MODE NOT ENABLED" << std::endl;
        return;
    }
    auto data = get_data_from_frame(frame);
    auto result = CanPacketDecoder::parse_packet(motor_, data);
    if (frame.can_id == motor_.get_recv_can_id() && result.valid) {
        update_mit_limits_from_data(motor_, data);
        motor_.update_state(result.state);
    }
}

can_frame HexmovrCANDevice::create_can_frame(canid_t send_can_id,
                                             const std::vector<uint8_t>& data) {
    can_frame frame;
    std::memset(&frame, 0, sizeof(frame));
    frame.can_id = send_can_id;
    frame.can_dlc = data.size();
    std::copy(data.begin(), data.end(), frame.data);
    return frame;
}

canfd_frame HexmovrCANDevice::create_canfd_frame(canid_t send_can_id,
                                                 const std::vector<uint8_t>& data) {
    canfd_frame frame;
    std::memset(&frame, 0, sizeof(frame));
    frame.can_id = send_can_id;
    frame.len = data.size();
    frame.flags = CANFD_BRS;
    std::copy(data.begin(), data.end(), frame.data);
    return frame;
}

std::vector<uint8_t> HexmovrCANDevice::get_data_from_frame(const can_frame& frame) {
    return std::vector<uint8_t>(frame.data, frame.data + frame.can_dlc);
}

std::vector<uint8_t> HexmovrCANDevice::get_data_from_frame(const canfd_frame& frame) {
    return std::vector<uint8_t>(frame.data, frame.data + frame.len);
}

}  // namespace openarm::hexmovr_motor
