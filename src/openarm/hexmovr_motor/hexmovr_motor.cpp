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

#include <openarm/hexmovr_motor/hexmovr_motor.hpp>

namespace openarm::hexmovr_motor {

Motor::Motor(uint32_t send_can_id, uint32_t recv_can_id, MITLimits mit_limits)
    : send_can_id_(send_can_id), recv_can_id_(recv_can_id), mit_limits_(mit_limits) {}

void Motor::set_mit_limits(const MITLimits& limits) { mit_limits_ = limits; }

void Motor::update_state(const MotorState& state) { state_ = state; }

}  // namespace openarm::hexmovr_motor
