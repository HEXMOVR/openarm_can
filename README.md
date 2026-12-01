# OpenArm CAN

`openarm_can` is the CAN communication library used by OpenArm robotic hardware.
It provides:

- a C++ API for SocketCAN;
- support for Damiao and HexMovr motor families;
- the `openarm-can-cli` configuration and diagnostics tool;
- C++ examples for low-level motor access and the top-level OpenArm API;
- optional experimental Python bindings.

This repository is part of [OpenArm](https://github.com/enactic/openarm/).
See the [OpenArm CAN documentation](https://docs.openarm.dev/software/can) for
the broader software setup.

> **Safety:** CAN commands can enable motors, release brakes, change motor
> parameters, and command motion. Secure the robot, keep an emergency stop
> available, and verify the CAN interface and motor IDs before sending control
> commands.


## Quick Start

### Prerequisites

- Linux with SocketCAN support
- CAN interface hardware
- For source builds: CMake 3.22+, a C++17 compiler, and Ninja or Make
- For the CLI target: `libcli11-dev` or an equivalent CLI11 installation

### 1. Install a released package

#### Ubuntu

* 22.04 Jammy Jellyfish
* 24.04 Noble Numbat

```bash
sudo apt install -y software-properties-common
sudo add-apt-repository -y ppa:openarm/main
sudo apt update
sudo apt install -y \
  libopenarm-can-dev \
  openarm-can-utils
```

#### AlmaLinux, CentOS, Fedora, RHEL, and Rocky Linux

1. Enable [EPEL](https://docs.fedoraproject.org/en-US/epel/). (Not required for [Fedora](https://fedoraproject.org/))
   * AlmaLinux 8 / Rocky Linux 8
     ```bash
     sudo dnf install -y epel-release
     sudo dnf config-manager --set-enabled powertools
     ```
   * AlmaLinux 9 & 10 / Rocky Linux 9 & 10
     ```bash
     sudo dnf install -y epel-release
     sudo crb enable
     ```
   * CentOS Stream 9
     ```bash
     sudo dnf config-manager --set-enabled crb
     sudo dnf install -y https://dl.fedoraproject.org/pub/epel/epel{,-next}-release-latest-9.noarch.rpm
     ```
   * CentOS Stream 10
     ```bash
     sudo dnf config-manager --set-enabled crb
     sudo dnf install -y https://dl.fedoraproject.org/pub/epel/epel-release-latest-10.noarch.rpm
     ```
   * RHEL 8 & 9 & 10
     ```bash
     releasever="$(. /etc/os-release && echo $VERSION_ID | grep -oE '^[0-9]+')"
     sudo subscription-manager repos --enable codeready-builder-for-rhel-$releasever-$(arch)-rpms
     sudo dnf install -y https://dl.fedoraproject.org/pub/epel/epel-release-latest-$releasever.noarch.rpm
     ```
2. Install the package.
   ```bash
   sudo dnf update
   sudo dnf install -y \
     openarm-can-devel \
     openarm-can-utils
   ```

### 2. Configure a CAN interface

Configure the interface before using the CLI or examples. The helper supports
Classic CAN and CAN-FD:

```bash
# CAN 2.0 (default)
openarm-can-configure-socketcan can0

# CAN-FD with 5Mbps data rate
openarm-can-configure-socketcan can0 -fd
```

For a manual Classic CAN setup:

```bash
sudo ip link set can0 down 2>/dev/null || true
sudo ip link set can0 type can bitrate 1000000
sudo ip link set can0 up
```

Check the interface state with:

```bash
ip -details link show can0
```

### 3. CLI diagnostics and configuration

`openarm-can-cli` provides a command-line interface for motor configuration and diagnostics.

```bash
# Configure CAN interface (default: 1Mbps nominal, 5Mbps data, CAN-FD)
openarm-can-cli -i can0 can_configure

# Configure with 1Mbps data rate (Classic CAN)
openarm-can-cli -i can0 can_configure -d 1000000 --no-fd

# Discover motors on the bus
openarm-can-cli -i can0 discover

# Monitor motor status (arm motors 1-8 by default)
openarm-can-cli -i can0 monitor

# Monitor specific motors
openarm-can-cli -i can0 monitor --id 1,2,3
```

Run `openarm-can-cli -h` for full usage.

### 4. Build from source

The standard CMake build produces the library, examples, motor sampling check,
and CLI. Disable the CLI if CLI11 is not installed:

```bash
git clone https://github.com/enactic/openarm_can.git
cd openarm_can

cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build
sudo cmake --install build
```

Without CLI11:

```bash
cmake -S . -B build \
  -DCMAKE_BUILD_TYPE=Release \
  -DOPENARM_CAN_BUILD_CLI=OFF
cmake --build build
```

See [dev/README.md](dev/README.md) for development and release instructions.

### 5. C++ library

```cpp
#include <openarm/can/socket/openarm.hpp>
#include <openarm/damiao_motor/dm_motor_constants.hpp>

openarm::can::socket::OpenArm arm("can0", true);  // CAN-FD enabled
std::vector<openarm::damiao_motor::MotorType> motor_types = {
    openarm::damiao_motor::MotorType::DM4310, openarm::damiao_motor::MotorType::DM4310};
std::vector<uint32_t> send_can_ids = {0x01, 0x02};
std::vector<uint32_t> recv_can_ids = {0x11, 0x12};

openarm.init_arm_motors(motor_types, send_can_ids, recv_can_ids);
openarm.enable_all();
```

See [dev/README.md](dev/README.md) for how to build.

### 6. Python (🚧 experimental)

> [!WARNING]
>
> ⚠️ **WARNING: UNSTABLE API** ⚠️
> Python bindings are currently a direct low level **temporary port**, and will change **DRASTICALLY**.
> The interface may break between versions. Use at your own risk! Discussions on the interface are welcome.

**Build & Install:**

Please ensure that you install the C++ library first, as `1. Install` or [dev/README.md](dev/README.md).

```bash
cd python

# Create and activate virtual environment (recommended)
python -m venv venv
source venv/bin/activate

pip install .
```

**Usage:**

```python
# WARNING: This API is unstable and will change!
import openarm_can as oa

arm = oa.OpenArm("can0", True)  # CAN-FD enabled
arm.init_arm_motors([oa.MotorType.DM4310], [0x01], [0x11])
arm.enable_all()
```

### 7. Examples

- **C++**: `examples/demo.cpp` - Complete arm control demo
- **HexMovr C++**: `examples/README-hexmovr.md` - HexMovr CAN debug and OpenArm API examples
- **Python**: `python/examples/example.py` - Basic Python usage

## For developers

### Format and lint checks

The CI formatting job is reproduced locally with:

```bash
python3 -m pip install pre-commit
pre-commit run --show-diff-on-failure --color=always --all-files
```

The hooks include `clang-format`, `cmake-format`, `autopep8`, `shellcheck`,
and `shfmt`. The first run may rewrite files; run the command again and verify
the resulting diff before committing.

### Repository layout

- `include/` and `src/`: C++ library headers and implementation;
- `setup/`: CLI, SocketCAN setup scripts, and sampling check;
- `examples/`: C++ examples, including HexMovr diagnostics;
- `python/`: experimental Python bindings;
- `dev/`: build and release notes.

## Related links

- 📚 Read the [documentation](https://docs.openarm.dev/software/can/)
- 💬 Join the community on [Discord](https://discord.gg/FsZaZ4z3We)
- 📬 Contact us through <openarm@enactic.ai>

## License

Licensed under the Apache License 2.0. See `LICENSE.txt` for details.

Copyright 2025 Enactic, Inc.

## Code of Conduct

All participation in the OpenArm project is governed by our [Code of Conduct](CODE_OF_CONDUCT.md).
