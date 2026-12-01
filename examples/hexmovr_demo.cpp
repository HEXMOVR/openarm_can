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

// Low-level HexMovr custom CAN debug tool.

#include <chrono>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <openarm/canbus/can_socket.hpp>
#include <openarm/hexmovr_motor/hexmovr_motor_device_collection.hpp>
#include <stdexcept>
#include <string>
#include <thread>

namespace {

uint32_t parse_id(const std::string& value) {
    return static_cast<uint32_t>(std::stoul(value, nullptr, 0));
}

double parse_double(const std::string& value) { return std::stod(value); }

int parse_int(const std::string& value) { return std::stoi(value); }

const char* brake_state_name(openarm::hexmovr_motor::BrakeState state) {
    switch (state) {
        case openarm::hexmovr_motor::BrakeState::OPEN:
            return "open";
        case openarm::hexmovr_motor::BrakeState::CLOSED:
            return "closed";
        case openarm::hexmovr_motor::BrakeState::UNKNOWN:
        default:
            return "unknown";
    }
}

openarm::hexmovr_motor::ControlParam parse_control_param(const std::string& name) {
    using openarm::hexmovr_motor::ControlParam;
    if (name == "pos-max-speed") return ControlParam::POSITION_MAX_SPEED;
    if (name == "max-q-current") return ControlParam::MAX_Q_CURRENT;
    if (name == "current-slope") return ControlParam::CURRENT_SLOPE;
    if (name == "velocity-accel") return ControlParam::VELOCITY_ACCELERATION;
    if (name == "position-kp") return ControlParam::POSITION_KP;
    if (name == "position-ki") return ControlParam::POSITION_KI;
    if (name == "velocity-kp") return ControlParam::VELOCITY_KP;
    if (name == "velocity-ki") return ControlParam::VELOCITY_KI;
    throw std::invalid_argument("unknown control parameter name.");
}

void validate_control_param_value(openarm::hexmovr_motor::ControlParam param, double value) {
    using openarm::hexmovr_motor::ControlParam;
    switch (param) {
        case ControlParam::POSITION_MAX_SPEED:
            if (value < 0.0 || value > 20.0) {
                throw std::invalid_argument("pos-max-speed must be in [0, 20] rad/s.");
            }
            break;
        case ControlParam::MAX_Q_CURRENT:
            if (value < 0.0 || value > 20.0) {
                throw std::invalid_argument("max-q-current must be in [0, 20] A.");
            }
            break;
        case ControlParam::CURRENT_SLOPE:
            if (value < 0.0 || value > 1000.0) {
                throw std::invalid_argument("current-slope must be in [0, 1000] A/s.");
            }
            break;
        case ControlParam::VELOCITY_ACCELERATION:
            if (value < 0.0 || value > 100.0) {
                throw std::invalid_argument("velocity-accel must be in [0, 100] rad/s^2.");
            }
            break;
        case ControlParam::POSITION_KP:
        case ControlParam::POSITION_KI:
        case ControlParam::VELOCITY_KP:
        case ControlParam::VELOCITY_KI:
            if (value < 0.0 || value > 1000.0) {
                throw std::invalid_argument("PID parameter must be in [0, 1000].");
            }
            break;
    }
}

openarm::hexmovr_motor::AdvancedParam parse_advanced_param(const std::string& name) {
    using openarm::hexmovr_motor::AdvancedParam;
    if (name == "trap-accel") return AdvancedParam::TRAPEZOID_ACCELERATION;
    if (name == "trap-decel") return AdvancedParam::TRAPEZOID_DECELERATION;
    if (name == "filter-bandwidth") return AdvancedParam::POSITION_FILTER_BANDWIDTH;
    if (name == "filter-inertia") return AdvancedParam::POSITION_FILTER_INERTIA;
    if (name == "filter-ff-current") return AdvancedParam::POSITION_FILTER_FEEDFORWARD_CURRENT;
    throw std::invalid_argument("unknown advanced parameter name.");
}

void validate_advanced_param_value(openarm::hexmovr_motor::AdvancedParam param, double value) {
    using openarm::hexmovr_motor::AdvancedParam;
    switch (param) {
        case AdvancedParam::TRAPEZOID_ACCELERATION:
        case AdvancedParam::TRAPEZOID_DECELERATION:
            if (value < 0.0 || value > 100.0) {
                throw std::invalid_argument(
                    "trapezoid acceleration/deceleration must be in [0, 100] rad/s^2.");
            }
            break;
        case AdvancedParam::POSITION_FILTER_BANDWIDTH:
            if (value < 1.0 || value > 500.0) {
                throw std::invalid_argument("filter-bandwidth must be in [1, 500] Hz.");
            }
            break;
        case AdvancedParam::POSITION_FILTER_INERTIA:
            if (value < 0.0 || value > 10.0) {
                throw std::invalid_argument("filter-inertia must be in [0, 10].");
            }
            break;
        case AdvancedParam::POSITION_FILTER_FEEDFORWARD_CURRENT:
            if (value < 0.0 || value > 20.0) {
                throw std::invalid_argument("filter-ff-current must be in [0, 20] A.");
            }
            break;
    }
}

int receive_frames(openarm::canbus::CANSocket& socket,
                   openarm::canbus::CANDeviceCollection& devices, int first_timeout_us) {
    int count = 0;
    int timeout_us = first_timeout_us;
    can_frame frame;
    while (socket.is_data_available(timeout_us) && socket.read_can_frame(frame)) {
        devices.dispatch_frame_callback(frame);
        ++count;
        timeout_us = 0;
    }
    return count;
}

void print_state(const openarm::hexmovr_motor::Motor& motor) {
    const auto& state = motor.get_state();
    const auto& mit_limits = motor.get_mit_limits();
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
    std::cout << "  CAN timeout: " << (state.can_timeout_enabled ? "enabled" : "disabled") << ", "
              << state.can_timeout_ms << " ms"
              << ", action_flags=0x" << std::hex << static_cast<int>(state.can_timeout_action_flags)
              << std::dec << "\n";
    std::cout << "  brake: " << brake_state_name(state.brake_state) << "\n";
    std::cout << "  versions: boot=" << state.boot_version
              << ", software=" << state.software_version << ", hardware=" << state.hardware_version
              << ", can=" << static_cast<int>(state.can_protocol_version) << "\n";
    std::cout << "  torque constant: " << state.torque_constant_nm_per_a << " Nm/A\n";
    std::cout << "  control params: pos_max_speed=" << state.position_max_speed_rad_s
              << " rad/s, max_q_current=" << state.max_q_current_a
              << " A, current_slope=" << state.current_slope_a_s
              << " A/s, velocity_accel=" << state.velocity_acceleration_rad_s2 << " rad/s^2\n";
    std::cout << "  PID: position_kp=" << state.position_kp << ", position_ki=" << state.position_ki
              << ", velocity_kp=" << state.velocity_kp << ", velocity_ki=" << state.velocity_ki
              << "\n";
    std::cout << "  advanced params: trap_accel=" << state.trapezoid_acceleration_rad_s2
              << " rad/s^2, trap_decel=" << state.trapezoid_deceleration_rad_s2
              << " rad/s^2, filter_bandwidth=" << state.position_filter_bandwidth_hz
              << " Hz, filter_inertia=" << state.position_filter_inertia_nm_per_turn_s2
              << ", filter_ff_current=" << state.position_filter_feedforward_current_a << " A\n";
    std::cout << "  configured device address: 0x" << std::hex
              << static_cast<int>(state.configured_device_address) << std::dec << "\n";
    std::cout << "  MIT limits: position=" << mit_limits.position_max_rad
              << " rad, velocity=" << mit_limits.velocity_max_rad_s
              << " rad/s, torque=" << mit_limits.torque_max_nm << " Nm\n";
    std::cout << "  MIT state: " << (state.in_mit_mode ? "active" : "inactive") << "\n";
    std::cout << "  position: " << state.position_rad << " rad\n";
    std::cout << "  velocity: " << state.velocity_rad_s << " rad/s\n";
    std::cout << "  torque: " << state.torque_nm << " Nm\n";
}

void print_usage(const char* program) {
    std::cerr
        << "Usage: " << program
        << " [can_interface] [device_address] "
           "[status|fast-state|read-current|read-velocity|read-position|current-zero|"
           "current-zero-check|read-version|read-motor-param|read-control-params|read-timeout|"
           "set-control-param <name> <value>|read-advanced-params|"
           "set-advanced-param <name> <value>|set-timeout <0|1> <ms> <flags>|"
           "read-address|set-address <new_addr> confirm|read-mit-limits|read-mit-state|"
           "mit-zero|mit-damping <kd> <duration_ms>|brake <read|open|close>|"
           "velocity <rad/s> <duration_ms>|relative-position <rad>|"
           "trapezoid-relative <rad>|filter-relative <rad>]\n"
        << "Example: " << program << " can0 0x01 trapezoid-relative 0.05\n";
}

}  // namespace

int main(int argc, char** argv) {
    if (argc > 7) {
        print_usage(argv[0]);
        return 2;
    }

    std::string interface = argc > 1 ? argv[1] : "can0";
    uint32_t device_address = argc > 2 ? parse_id(argv[2]) : 0x01;
    std::string command = argc > 3 ? argv[3] : "status";

    try {
        std::cout << "Opening " << interface << " for HexMovr standard CAN..." << std::endl;
        openarm::canbus::CANSocket socket(interface, false);
        openarm::hexmovr_motor::HexmovrDeviceCollection motors(socket);
        motors.init_motor_devices({device_address}, {device_address});

        std::cout << "Clearing faults on device 0x" << std::hex << device_address << std::dec
                  << "..." << std::endl;
        motors.clear_error_all();
        receive_frames(socket, motors.get_device_collection(), 50000);

        int received = 0;
        if (command == "status") {
            std::cout << "Requesting status..." << std::endl;
            motors.read_status_all();
            received = receive_frames(socket, motors.get_device_collection(), 100000);
        } else if (command == "fast-state") {
            std::cout << "Requesting fast state..." << std::endl;
            motors.read_fast_state_all();
            received = receive_frames(socket, motors.get_device_collection(), 100000);
        } else if (command == "read-current") {
            std::cout << "Requesting Q-axis current..." << std::endl;
            motors.read_current_all();
            received = receive_frames(socket, motors.get_device_collection(), 100000);
        } else if (command == "read-velocity") {
            std::cout << "Requesting velocity..." << std::endl;
            motors.read_velocity_all();
            received = receive_frames(socket, motors.get_device_collection(), 100000);
        } else if (command == "read-position") {
            std::cout << "Requesting position..." << std::endl;
            motors.read_position_all();
            received = receive_frames(socket, motors.get_device_collection(), 100000);
        } else if (command == "read-version") {
            std::cout << "Requesting version information..." << std::endl;
            motors.read_version_all();
            received = receive_frames(socket, motors.get_device_collection(), 100000);
        } else if (command == "read-motor-param") {
            std::cout << "Requesting motor parameters..." << std::endl;
            motors.read_motor_param_all();
            received = receive_frames(socket, motors.get_device_collection(), 100000);
        } else if (command == "read-control-params") {
            std::cout << "Requesting control parameters..." << std::endl;
            const std::vector<openarm::hexmovr_motor::ControlParam> params = {
                openarm::hexmovr_motor::ControlParam::POSITION_MAX_SPEED,
                openarm::hexmovr_motor::ControlParam::MAX_Q_CURRENT,
                openarm::hexmovr_motor::ControlParam::CURRENT_SLOPE,
                openarm::hexmovr_motor::ControlParam::VELOCITY_ACCELERATION,
                openarm::hexmovr_motor::ControlParam::POSITION_KP,
                openarm::hexmovr_motor::ControlParam::POSITION_KI,
                openarm::hexmovr_motor::ControlParam::VELOCITY_KP,
                openarm::hexmovr_motor::ControlParam::VELOCITY_KI};
            for (auto param : params) {
                motors.read_control_param_all(param);
                received += receive_frames(socket, motors.get_device_collection(), 100000);
            }
        } else if (command == "set-control-param") {
            if (argc != 6) {
                print_usage(argv[0]);
                return 2;
            }
            auto param = parse_control_param(argv[4]);
            double value = parse_double(argv[5]);
            validate_control_param_value(param, value);

            std::cout << "Writing control parameter..." << std::endl;
            motors.write_control_param_all(param, {value});
            received = receive_frames(socket, motors.get_device_collection(), 100000);
        } else if (command == "read-advanced-params") {
            std::cout << "Requesting advanced parameters..." << std::endl;
            const std::vector<openarm::hexmovr_motor::AdvancedParam> params = {
                openarm::hexmovr_motor::AdvancedParam::TRAPEZOID_ACCELERATION,
                openarm::hexmovr_motor::AdvancedParam::TRAPEZOID_DECELERATION,
                openarm::hexmovr_motor::AdvancedParam::POSITION_FILTER_BANDWIDTH,
                openarm::hexmovr_motor::AdvancedParam::POSITION_FILTER_INERTIA,
                openarm::hexmovr_motor::AdvancedParam::POSITION_FILTER_FEEDFORWARD_CURRENT};
            for (auto param : params) {
                motors.read_advanced_param_all(param);
                received += receive_frames(socket, motors.get_device_collection(), 100000);
            }
        } else if (command == "set-advanced-param") {
            if (argc != 6) {
                print_usage(argv[0]);
                return 2;
            }
            auto param = parse_advanced_param(argv[4]);
            double value = parse_double(argv[5]);
            validate_advanced_param_value(param, value);

            std::cout << "Writing advanced parameter..." << std::endl;
            motors.write_advanced_param_all(param, {value});
            received = receive_frames(socket, motors.get_device_collection(), 100000);
        } else if (command == "read-timeout") {
            std::cout << "Requesting CAN timeout configuration..." << std::endl;
            motors.read_can_timeout_all();
            received = receive_frames(socket, motors.get_device_collection(), 100000);
        } else if (command == "set-timeout") {
            if (argc != 7) {
                print_usage(argv[0]);
                return 2;
            }

            int enabled = parse_int(argv[4]);
            int timeout_ms = parse_int(argv[5]);
            uint8_t action_flags = static_cast<uint8_t>(parse_id(argv[6]));
            if (enabled != 0 && enabled != 1) {
                throw std::invalid_argument("timeout enabled must be 0 or 1.");
            }
            if (timeout_ms < 100 || timeout_ms > 30000) {
                throw std::invalid_argument("timeout_ms must be in [100, 30000].");
            }
            if ((action_flags & ~0x03) != 0) {
                throw std::invalid_argument("timeout action flags only support bits 0 and 1.");
            }

            openarm::hexmovr_motor::CANTimeoutParam timeout_param{
                enabled != 0, static_cast<uint16_t>(timeout_ms), action_flags};
            std::cout << "Writing CAN timeout configuration..." << std::endl;
            motors.write_can_timeout_all({timeout_param});
            received = receive_frames(socket, motors.get_device_collection(), 100000);
        } else if (command == "read-address") {
            std::cout << "Requesting configured device address..." << std::endl;
            motors.read_device_address_all();
            received = receive_frames(socket, motors.get_device_collection(), 100000);
        } else if (command == "set-address") {
            if (argc != 6 || std::string(argv[5]) != "confirm") {
                print_usage(argv[0]);
                return 2;
            }
            uint32_t new_address = parse_id(argv[4]);
            if (new_address < 1 || new_address > 254) {
                throw std::invalid_argument("new device address must be in [1, 254].");
            }

            std::cout << "Writing device address 0x" << std::hex << new_address << std::dec
                      << ". Power-cycle or reboot the device for the change to take effect."
                      << std::endl;
            motors.write_device_address_one(0, static_cast<uint8_t>(new_address));
            received = receive_frames(socket, motors.get_device_collection(), 100000);
        } else if (command == "read-mit-limits") {
            std::cout << "Requesting MIT limits..." << std::endl;
            motors.read_mit_limits_all();
            received = receive_frames(socket, motors.get_device_collection(), 100000);
        } else if (command == "read-mit-state") {
            std::cout << "Requesting MIT state..." << std::endl;
            motors.read_mit_state_all();
            received = receive_frames(socket, motors.get_device_collection(), 100000);
        } else if (command == "mit-zero") {
            std::cout << "Requesting MIT limits before zero command..." << std::endl;
            motors.read_mit_limits_all();
            int limit_frames = receive_frames(socket, motors.get_device_collection(), 100000);

            std::cout << "Sending zero MIT control command..." << std::endl;
            motors.mit_control_one(0, openarm::hexmovr_motor::MITParam{0.0, 0.0, 0.0, 0.0, 0.0});
            int control_frames = receive_frames(socket, motors.get_device_collection(), 100000);

            std::cout << "Requesting MIT state after zero command..." << std::endl;
            motors.read_mit_state_all();
            int state_frames = receive_frames(socket, motors.get_device_collection(), 100000);
            received = limit_frames + control_frames + state_frames;
        } else if (command == "mit-damping") {
            if (argc != 6) {
                print_usage(argv[0]);
                return 2;
            }

            double kd = parse_double(argv[4]);
            int duration_ms = parse_int(argv[5]);
            if (kd < 0.0 || kd > 0.5) {
                throw std::invalid_argument("MIT damping kd must be in [0, 0.5].");
            }
            if (duration_ms < 0 || duration_ms > 3000) {
                throw std::invalid_argument("duration_ms must be in [0, 3000].");
            }

            std::cout << "Requesting MIT limits before damping command..." << std::endl;
            motors.read_mit_limits_all();
            int limit_frames = receive_frames(socket, motors.get_device_collection(), 100000);

            std::cout << "Sending MIT damping command: kd=" << kd << " for " << duration_ms
                      << " ms..." << std::endl;
            motors.mit_control_one(0, openarm::hexmovr_motor::MITParam{0.0, kd, 0.0, 0.0, 0.0});
            int control_frames = receive_frames(socket, motors.get_device_collection(), 100000);

            if (duration_ms > 0) {
                std::this_thread::sleep_for(std::chrono::milliseconds(duration_ms));
            }

            std::cout << "Requesting MIT state after damping command..." << std::endl;
            motors.read_mit_state_all();
            int state_frames = receive_frames(socket, motors.get_device_collection(), 100000);
            received = limit_frames + control_frames + state_frames;
        } else if (command == "brake") {
            if (argc != 5) {
                print_usage(argv[0]);
                return 2;
            }

            std::string brake_command = argv[4];
            if (brake_command == "read") {
                std::cout << "Requesting brake state..." << std::endl;
                motors.read_brake_state_all();
            } else if (brake_command == "open") {
                std::cout << "Opening brake switch..." << std::endl;
                motors.brake_control_all(openarm::hexmovr_motor::BrakeCommand::OPEN);
            } else if (brake_command == "close") {
                std::cout << "Closing brake switch..." << std::endl;
                motors.brake_control_all(openarm::hexmovr_motor::BrakeCommand::CLOSE);
            } else {
                print_usage(argv[0]);
                return 2;
            }
            received = receive_frames(socket, motors.get_device_collection(), 100000);
        } else if (command == "current-zero") {
            std::cout << "Sending 0A current control command..." << std::endl;
            motors.current_control_one(0, 0.0);
            received = receive_frames(socket, motors.get_device_collection(), 100000);
        } else if (command == "current-zero-check") {
            std::cout << "Requesting status before current control..." << std::endl;
            motors.read_status_all();
            int status_before_frames =
                receive_frames(socket, motors.get_device_collection(), 100000);
            std::cout << "Status before current control received " << status_before_frames
                      << " frame(s)." << std::endl;
            print_state(motors.get_motor(0));

            std::cout << "Sending 0A current control command..." << std::endl;
            motors.current_control_one(0, 0.0);
            int current_frames = receive_frames(socket, motors.get_device_collection(), 100000);
            std::cout << "Current control response received " << current_frames << " frame(s)."
                      << std::endl;
            print_state(motors.get_motor(0));

            std::cout << "Requesting status after current control..." << std::endl;
            motors.read_status_all();
            int status_after_frames =
                receive_frames(socket, motors.get_device_collection(), 100000);
            std::cout << "Status after current control received " << status_after_frames
                      << " frame(s)." << std::endl;
            received = status_before_frames + current_frames + status_after_frames;
        } else if (command == "velocity") {
            if (argc != 6) {
                print_usage(argv[0]);
                return 2;
            }

            double velocity_rad_s = parse_double(argv[4]);
            int duration_ms = parse_int(argv[5]);
            if (duration_ms < 0 || duration_ms > 3000) {
                throw std::invalid_argument("duration_ms must be in [0, 3000].");
            }
            if (velocity_rad_s < -1.0 || velocity_rad_s > 1.0) {
                throw std::invalid_argument("velocity rad/s must be in [-1.0, 1.0].");
            }

            std::cout << "Sending velocity control command: " << velocity_rad_s << " rad/s for "
                      << duration_ms << " ms..." << std::endl;
            motors.velocity_control_one(0, velocity_rad_s);
            int velocity_frames = receive_frames(socket, motors.get_device_collection(), 100000);
            std::cout << "Velocity control response received " << velocity_frames << " frame(s)."
                      << std::endl;

            if (duration_ms > 0) {
                std::this_thread::sleep_for(std::chrono::milliseconds(duration_ms));
            }

            std::cout << "Requesting fast state after velocity command..." << std::endl;
            motors.read_fast_state_all();
            int fast_state_frames = receive_frames(socket, motors.get_device_collection(), 100000);
            received = velocity_frames + fast_state_frames;
        } else if (command == "relative-position") {
            if (argc != 5) {
                print_usage(argv[0]);
                return 2;
            }

            double position_rad = parse_double(argv[4]);
            if (position_rad < -0.2 || position_rad > 0.2) {
                throw std::invalid_argument("relative position rad must be in [-0.2, 0.2].");
            }

            std::cout << "Sending relative position command: " << position_rad << " rad..."
                      << std::endl;
            motors.relative_position_control_one(0, position_rad);
            int position_frames = receive_frames(socket, motors.get_device_collection(), 100000);
            std::cout << "Relative position response received " << position_frames << " frame(s)."
                      << std::endl;

            std::this_thread::sleep_for(std::chrono::milliseconds(300));

            std::cout << "Requesting fast state after relative position command..." << std::endl;
            motors.read_fast_state_all();
            int fast_state_frames = receive_frames(socket, motors.get_device_collection(), 100000);
            received = position_frames + fast_state_frames;
        } else if (command == "trapezoid-relative") {
            if (argc != 5) {
                print_usage(argv[0]);
                return 2;
            }

            double position_rad = parse_double(argv[4]);
            if (position_rad < -0.2 || position_rad > 0.2) {
                throw std::invalid_argument(
                    "trapezoid relative position rad must be in [-0.2, 0.2].");
            }

            std::cout << "Sending trapezoid relative position command: " << position_rad
                      << " rad..." << std::endl;
            motors.trapezoid_position_control_one(0, openarm::hexmovr_motor::PositionType::RELATIVE,
                                                  position_rad);
            int position_frames = receive_frames(socket, motors.get_device_collection(), 100000);

            std::this_thread::sleep_for(std::chrono::milliseconds(300));
            motors.read_fast_state_all();
            int fast_state_frames = receive_frames(socket, motors.get_device_collection(), 100000);
            received = position_frames + fast_state_frames;
        } else if (command == "filter-relative") {
            if (argc != 5) {
                print_usage(argv[0]);
                return 2;
            }

            double position_rad = parse_double(argv[4]);
            if (position_rad < -0.2 || position_rad > 0.2) {
                throw std::invalid_argument("filter relative position rad must be in [-0.2, 0.2].");
            }

            std::cout << "Sending position filter relative command: " << position_rad << " rad..."
                      << std::endl;
            motors.position_filter_control_one(0, openarm::hexmovr_motor::PositionType::RELATIVE,
                                               position_rad);
            int position_frames = receive_frames(socket, motors.get_device_collection(), 100000);

            std::this_thread::sleep_for(std::chrono::milliseconds(300));
            motors.read_fast_state_all();
            int fast_state_frames = receive_frames(socket, motors.get_device_collection(), 100000);
            received = position_frames + fast_state_frames;
        } else {
            print_usage(argv[0]);
            return 2;
        }

        std::cout << "Received " << received << " frame(s)." << std::endl;
        print_state(motors.get_motor(0));

        std::cout << "Sending free motor command..." << std::endl;
        motors.free_all();
        receive_frames(socket, motors.get_device_collection(), 50000);

        return received > 0 ? 0 : 1;
    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << std::endl;
        return 1;
    }
}
