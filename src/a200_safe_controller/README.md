# A200 Safe Controller — ROS 2 Jazzy

This ROS 2 `controller_interface` plugin claims two command interfaces:
`left_track_joint/output_percent`, `right_track_joint/output_percent`.

Message on `/a200_safe_controller/commands` (`std_msgs/msg/Float64MultiArray`):
`data: [left_percent, right_percent, ramp_seconds]`.

- `command_timeout` = 1 s since the most recent valid received message, based on steady clock.
- On timeout, output immediately becomes `[0, 0]`; a new valid message is needed to restart.
- Repeated same command refreshes timeout without restarting ramp.
- Negative `ramp_seconds` or values above `max_ramp_seconds` are rejected.
- Percent commands are clamped to `max_output_percent`.
- `ramp_seconds=0` gives immediate changes, subject to safety clamp.
- No guarantee of physical robot speed or physical emergency stop.

## Config additions to existing `a200_ros2_control/config/controllers.yaml`

```yaml
controller_manager:
  ros__parameters:
    update_rate: 20
    hardware_components_initial_state:
      inactive:
        - A200HorizonSystem
    joint_state_broadcaster:
      type: joint_state_broadcaster/JointStateBroadcaster
    a200_safe_controller:
      type: a200_safe_controller/A200SafeController

a200_safe_controller:
  ros__parameters:
    command_timeout: 1.0
    max_output_percent: 5.0
    max_ramp_seconds: 30.0
```

Do **not** activate the existing `a200_test_controller` simultaneously: both claim the same interfaces.

## Build

```bash
cp -r a200_safe_controller ~/ros2_control_ws/src/
cd ~/ros2_control_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select a200_safe_controller --symlink-install
source install/setup.bash
```

Restart `ros2_control` after editing the YAML. Stop `clearpath-platform.service`,
confirm URDF `<param name="enable_motion">false</param>`,
activate hardware, and spawn only the new controller.

```bash
ros2 control set_hardware_component_state A200HorizonSystem active
ros2 run controller_manager spawner a200_safe_controller -c /controller_manager
ros2 topic pub -r 5 /a200_safe_controller/commands std_msgs/msg/Float64MultiArray '{data: [5.0, 0.0, 2.0]}'
```

During first testing, motion is blocked by the hardware plugin. Once you stop publishing, verify raw ROS commands become zero within 1 second.

## Limitations

The watchdog runs inside the ros2_control process. It cannot stop the motors if this process, PC or serial link fails. Confirm the Husky firmware's independent motor watchdog / emergency stop before enabling actual motion. No separate speed feedback control is provided: output is percentage, not m/s.

The package is provided as a starting point and was not compiled against the target robot's Jazzy installation in this environment. Validate build and test without motion first.
