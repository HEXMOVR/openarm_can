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

// Top-level OpenArm API example for HexMovr custom CAN motors.

#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <openarm/can/socket/openarm.hpp>
#include <string>

namespace {

uint32_t parse_id(const std::string& value) {
    return static_cast<uint32_t>(std::stoul(value, nullptr, 0));
}

void print_state(const openarm::hexmovr_motor::Motor& motor) {
    const auto& state = motor.get_state();
    std::cout << std::fixed << std::setprecision(4);
    std::cout << "motor tx=0x" << std::hex << motor.get_send_can_id() << " rx=0x"
              << motor.get_recv_can_id() << std::dec << "\n";
    std::cout << "  valid: " << (state.valid ? "yes" : "no") << "\n";
    std::cout << "  bus voltage: " << state.bus_voltage_v << " V\n";
    std::cout << "  bus current: " << state.bus_current_a << " A\n";
    std::cout << "  q current: " << state.q_current_a << " A\n";
    std::cout << "  temperature: " << state.temperature_c << " C\n";
    std::cout << "  run mode: " << static_cast<int>(state.run_mode) << "\n";
    std::cout << "  fault code: 0x" << std::hex << static_cast<int>(state.fault_code) << std::dec
              << "\n";
    std::cout << "  position: " << state.position_rad << " rad\n";
    std::cout << "  velocity: " << state.velocity_rad_s << " rad/s\n";
}

void print_usage(const char* program) {
    std::cerr << "Usage: " << program << " [can_interface] [device_address]\n"
              << "Example: " << program << " can0 0x01\n";
}

}  // namespace

int main(int argc, char** argv) {
    if (argc > 3) {
        print_usage(argv[0]);
        return 2;
    }

    std::string interface = argc > 1 ? argv[1] : "can0";
    uint32_t device_address = argc > 2 ? parse_id(argv[2]) : 0x01;

    try {
        openarm::can::socket::OpenArm openarm(interface, false);
        openarm.init_hexmovr_motors({device_address}, {device_address});

        openarm.get_hexmovr().read_status_all();
        openarm.recv_all(100000);
        print_state(openarm.get_hexmovr().get_motor(0));

        openarm.get_hexmovr().read_fast_state_all();
        openarm.recv_all(100000);
        print_state(openarm.get_hexmovr().get_motor(0));

        openarm.get_hexmovr().free_all();
        openarm.recv_all(50000);
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << std::endl;
        return 1;
    }
}
