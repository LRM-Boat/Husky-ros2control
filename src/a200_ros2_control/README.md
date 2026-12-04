# a200_ros2_control (starter, ROS 2 Jazzy)

A minimal Horizon hardware plugin for Husky A200, using the standalone C++
`a200_driver` CMake target from `~/husky_drivers`. This is an initial integration,
not a production-ready motor controller.

## Preconditions

- ROS_DISTRO must be verified. Sources target Jazzy.
- Existing C++ library in `~/husky_drivers` must build and provide target `a200_driver`.
- `clearpath-platform.service` must not own `/dev/clearpath/prolific`.
- Hardware E-stop and physical safety measures must be available.

## Install (Ubuntu 24.04 / Jazzy)

```sh
source /opt/ros/jazzy/setup.bash
sudo apt update
sudo apt install ros-jazzy-ros2-control ros-jazzy-ros2-controllers \
  ros-jazzy-robot-state-publisher python3-colcon-common-extensions
mkdir -p ~/ros2_ws/src
cp -a a200_ros2_control ~/ros2_ws/src/
cd ~/ros2_ws
colcon build --symlink-install --packages-select a200_ros2_control \
  --cmake-args -DA200_DRIVER_SOURCE_DIR=/home/robot/husky_drivers
source install/setup.bash
```

## First test: inert hardware

`enable_motion=false` in the included URDF, so `write()` always sends zero
output, even if a controller somehow supplies nonzero commands.

```sh
sudo systemctl stop clearpath-platform.service
sudo fuser -v /dev/clearpath/prolific
ros2 launch a200_ros2_control a200_control.launch.py
```

In a second sourced terminal:

```sh
ros2 control list_hardware_components
ros2 control list_hardware_interfaces
ros2 control set_hardware_component_state A200HorizonSystem active
ros2 control list_hardware_interfaces
```

The hardware component starts **inactive**, so it doesn't open the serial port
until configured. Its `on_configure()` opens port and performs Horizon Echo.
`on_activate()` sends zeros and enables periodic reading/writing.

## Next development steps

1. Validate left/right mapping of encoder indices.
2. Convert Horizon raw readings to actual SI units before offering standard
   `position`/`velocity` state interfaces.
3. Add a command watchdog to the eventual ROS controller; controller_manager
   periodic `write()` alone does not imply fresh user commands.
4. Add command-controller, diagnostics, timestamps and bounded serial I/O.
5. When enabling real movement, validate E-stop and safety independently.

IMPORTANT: The URDF is intentionally minimal and does not describe real Husky
geometry. Do not use it for navigation, RViz physical visualization, or odometry.

The plugin has **not** been compiled against ROS in this environment.
