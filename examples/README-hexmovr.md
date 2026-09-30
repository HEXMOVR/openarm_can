# HexMovr CAN Examples

These examples exercise HexMovr motors with the custom standard CAN protocol.
They use Classic CAN frames, 1 Mbps by default, and send host commands with
`0x100 | device_address`.

## Build

If `CLI11` is not installed, disable the CLI target:

```bash
cmake -S . -B build -DBUILD_TESTING=OFF -DOPENARM_CAN_BUILD_CLI=OFF
cmake --build build --target hexmovr-can-demo hexmovr-openarm-demo
```

## SocketCAN Setup

```bash
sudo ip link set can0 down
sudo ip link set can0 type can bitrate 1000000
sudo ip link set can0 up
```

## Low-Level Debug Tool

`hexmovr-can-demo` uses `HexmovrDeviceCollection` directly.

```bash
./build/hexmovr-can-demo can0 0x01 status
./build/hexmovr-can-demo can0 0x01 fast-state
./build/hexmovr-can-demo can0 0x01 read-current
./build/hexmovr-can-demo can0 0x01 read-velocity
./build/hexmovr-can-demo can0 0x01 read-position
./build/hexmovr-can-demo can0 0x01 read-version
./build/hexmovr-can-demo can0 0x01 read-motor-param
./build/hexmovr-can-demo can0 0x01 read-control-params
./build/hexmovr-can-demo can0 0x01 set-control-param max-q-current 3.0
./build/hexmovr-can-demo can0 0x01 read-advanced-params
./build/hexmovr-can-demo can0 0x01 set-advanced-param trap-accel 1.0
./build/hexmovr-can-demo can0 0x01 read-timeout
./build/hexmovr-can-demo can0 0x01 set-timeout 1 5000 0x0
./build/hexmovr-can-demo can0 0x01 read-address
./build/hexmovr-can-demo can0 0x01 set-address 0x02 confirm
./build/hexmovr-can-demo can0 0x01 read-mit-limits
./build/hexmovr-can-demo can0 0x01 read-mit-state
./build/hexmovr-can-demo can0 0x01 mit-zero
./build/hexmovr-can-demo can0 0x01 mit-damping 0.2 500
./build/hexmovr-can-demo can0 0x01 brake read
./build/hexmovr-can-demo can0 0x01 brake open
./build/hexmovr-can-demo can0 0x01 brake close
./build/hexmovr-can-demo can0 0x01 current-zero-check
./build/hexmovr-can-demo can0 0x01 velocity 0.05 300
./build/hexmovr-can-demo can0 0x01 relative-position 0.05
./build/hexmovr-can-demo can0 0x01 trapezoid-relative 0.05
./build/hexmovr-can-demo can0 0x01 filter-relative 0.05
```

Verified commands:

- `0xA0` version: boot, software, hardware, and CAN protocol version.
- `0xAE` status: bus voltage, bus current, temperature, run mode, fault code.
- `0xA1` current: Q-axis current.
- `0xA2` velocity: motor velocity.
- `0xA3` position: single-turn and multi-turn position.
- `0xA4` fast state: temperature, Q-axis current, velocity, single-turn position.
- `0xB0` motor parameter: torque constant.
- `0xB2` to `0xB9` control parameters: position max speed, max Q-axis current,
  current slope, velocity acceleration, and position/velocity PID parameters.
- `0xB2` to `0xB9` control parameter writes: available through explicit
  `set-control-param <name> <value>` commands with conservative example-side
  range checks.
- `0xC0` current control: tested with `0A`.
- `0xC1` velocity control: tested with low speed and automatic free-state exit.
- `0xC3` relative position control: tested with small relative moves.
- `0xCD` CAN timeout: read and write timeout enable, duration, and action flags.
- `0xCE` brake control: read, open, and close the brake switch output.
- `0xBA` device address: read and protected write. Address changes are saved but
  require a power cycle or reboot to take effect.
- `0xD0` and `0xD1` trapezoid acceleration/deceleration parameters.
- `0xD5`, `0xD6`, and `0xD7` position filter parameters.
- `0xDA` trapezoid position control.
- `0xDC` position filter control.
- `0xF0` MIT limits: read Pos_Max, Vel_Max, and T_Max.
- `0xF1` MIT state: read MIT position, velocity, torque, and state flags.
- MIT zero control frame: sends `kp=0`, `kd=0`, `q=0`, `dq=0`, `tau=0`,
  reads `0xF1`, and exits with `0xCF`.
- MIT damping control frame: sends `kp=0`, small `kd`, `q=0`, `dq=0`,
  `tau=0`, reads `0xF1`, and exits with `0xCF`.
- `0xCF` free motor: sent at the end of motion-related examples.

Motion-related commands have conservative argument limits in the example:

- `velocity`: `[-1.0, 1.0] rad/s`, duration `[0, 3000] ms`.
- `relative-position`: `[-0.2, 0.2] rad`.
- `mit-damping`: `kd` in `[0, 0.5]`, duration `[0, 3000] ms`.
- `set-advanced-param`: supported names are `trap-accel`, `trap-decel`,
  `filter-bandwidth`, `filter-inertia`, and `filter-ff-current`.
- `trapezoid-relative` and `filter-relative`: relative position in `[-0.2, 0.2] rad`.
- `set-timeout`: timeout `[100, 30000] ms`; action flags only support bits 0 and 1.
- `set-control-param`: supported names are `pos-max-speed`, `max-q-current`,
  `current-slope`, `velocity-accel`, `position-kp`, `position-ki`,
  `velocity-kp`, and `velocity-ki`.
- `set-address`: requires `confirm` and accepts only addresses in `[1, 254]`.

`set-timeout` action flags follow the protocol:

- Bit 0: communication fault code cannot be cleared by software.
- Bit 1: open the brake switch on timeout.

## OpenArm API Example

`hexmovr-openarm-demo` verifies that HexMovr devices are registered through the
top-level `OpenArm` receive dispatcher.

```bash
./build/hexmovr-openarm-demo can0 0x01
```

This example reads `0xAE`, then `0xA4`, and finally sends `0xCF`.

## Notes

- `0xAE` does not contain position or velocity.
- `0xA4` does not contain bus voltage, bus current, run mode, or fault code.
- The driver merges partial state updates, so reading `0xAE` followed by `0xA4`
  preserves bus/fault fields while updating position and velocity.
- `HexmovrDeviceCollection` exposes both `*_one()` and `*_all()` methods for
  reads and core controls. Batch control methods validate that parameter vector
  sizes match the motor count.
