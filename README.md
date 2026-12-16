# cubemars_hardware

This package contains a [ros2_control](https://control.ros.org/master/index.html) hardware interface to control the CubeMars AK series motors with a `SystemInterface`. It was tested on two AK70-10.

## Motor Setup
The package assumes that the motor is setup in servo mode.

To adjust the motor settings you connect the motor with the R-link and use the "Upper Computer" program. More information is available on the CubeMars [Technical Support and Download page](https://www.cubemars.com/article.php?id=261).

Make sure that you enable "Send status over CAN" (called `send_can_status` in AppParams). Otherwise the state interfaces will not work properly. Also, the upload frequency of the actuators should be at least as fast as the update rate of the controller manager. If no CAN message is received during one update loop you will get a warning in the `read` function.

Example motor settings can be found in [our main repo](https://github.com/OpenFieldAutomation-OFA/ros-weed-control/tree/main/.motor_params/cubemars).

## SocketCAN
SocketCAN is used to handle the communication between the motors and the Linux system. You need a working CAN interface for this to work. The exact setup will depend on your hardware but you will at least have to intitialize the interface.
```bash
sudo ip link set can0 type can bitrate 1000000
sudo ip link set can0 up
```
When typing `ifconfig` you should then see the CAN interface. You can use `can-utils` to read all incoming messages.
```bash
sudo apt install can-utils
candump can0
```

## Hardware Interface
The following command interfaces are published:
- `position`: Position(-Speed) Loop Mode
- `velocity`: Speed Loop Mode
- `effort`: Current Loop Mode

Your `ros2_control` controller can only claim one of the command interfaces. Claiming multiple command interfaces at the same time is not possible.

The following state interfaces are published:
- `position`
- `velocity`
- `effort`
- `temperature`

The hardware interfaces can also be listed by starting the controller manager and running the following command.
```
ros2 control list_hardware_interfaces
```

## `ros2_control` Parameters
An example `ros2_control` URDF config with this hardware interface can be found in [our main repo](https://github.com/OpenFieldAutomation-OFA/ros-weed-control/blob/main/ofa_moveit_config/ros2_control/ofa_robot.ros2_control.xacro).

`hardware` tag:
- `can_interface`: name of the Linux CAN interface, e. g. `can0`
- `direction_velocity_threshold`: OPTIONAL. Speed above which a joint counts as moving up or down, in the joint's velocity unit ($\text{m}/\text{s}$ with `use_meters`, otherwise $\text{rad}/\text{s}$). Default 5e-5. (see explanation below)
- `direction_debounce_frames`: OPTIONAL. Consecutive readings of a new direction needed before the reported direction changes. Default 5; 1 disables the debounce. (see explanation below)

`joint` tag:
- `can_id`: CAN ID of the actuator
- `pole_pairs`: Pole pairs. Used for unit conversion
- `gear_ratio`: Gear ratio. Used for unit conversion
- `kt`: Torque constant. Used to convert current to torque
- `trq_limit`: OPTIONAL. Torque limit. If the limit is reached the motor is disabled and the hardware interface is shutdown.
- `enc_off`: OPTIONAL. Encoder offset in $\text{rad}$. (see explanation below)
- `vel_limit`: OPTIONAL. Velocity limit in $\text{rad}/\text{s}$. (see explanation below)
- `acc_limit`: OPTIONAL. Acceleration limit in $\text{rad}/\text{s}^2$. (see explanation below)
- `read_only`: OPTIONAL. If set to 1, the current position is logged and no commands are sent to the motors.
- `max_range`: OPTIONAL. Lift stroke in $\text{m}$ (or $\text{rad}$). Enables calibration and sets its search range. Default 0 (no calibration).
- `max_position`: OPTIONAL. Highest position (same unit as `max_range`) the joint may be commanded to once calibrated. Default 0, meaning `max_range`. (see explanation below)

### Encoder Offset
For single-encoder motors there might be an offset between your desired origin and the zero position of the motor on startup. You can compensate for this offset by using `enc_off`. Note that for this to work properly, the motor has to be close to the origin on startup, otherwise the encoder value will wrap around.

Models with an output encoder can remember a permanent zero position. It can be set using the following command (replace `XX` with the hexadecimal representation of the CAN ID).
```
cansend can0 000005XX#01
```

### Velocity and Acceleration Limits
The `position` command interface will by default use the Position Mode (servo mode 4) where the motor runs to the specified position at maximum speed and acceleration. If you want to use the Position-Speed Loop Mode (servo mode 6) you have to specify BOTH `vel_limit` and `acc_limit`. This will limit the maximum acceleration and velocity of the motor (trajectory planning). This does not work well together with a `joint_trajectory_controller`.

Note that these limits have no effect if only one is set or if you don't use the `position` command interface.

### Top Limit and Stored Lift Position
Once calibrated, position commands are capped at the top limit: the smaller of `max_range` and `max_position` (`max_range` when `max_position` is not positive). Calibration itself (finding the bottom and the midpoint) still uses the full `max_range`.

The lift position is saved in the DB (`db_get_lift_state_service` / `db_set_lift_state_service`) whenever the calibrated lift moves. A midpoint calibration finishes at the saved position if it lies within [0, top limit], otherwise at the bottom. The saved position is loaded at start and reloaded each time a calibration starts, so a value changed in the DB (for example to 0 to recover a lift that faulted at the top) is used by the next calibration without a restart. Nothing is saved while calibrating; the first move after calibration replaces the saved value.

### Motion Direction
Each joint's `MotorCommand` on the status topic (`status_topic`) carries `motion_direction`: `DIRECTION_UP` or `DIRECTION_DOWN` while the joint moves faster than `direction_velocity_threshold`, `DIRECTION_STOPPED` otherwise. Up is the direction in which the reported position rises. The direction comes from the measured velocity, so every motion counts, including calibration and lowering. It only changes after `direction_debounce_frames` consecutive readings of the new direction, and it is reset to `DIRECTION_STOPPED` when the lift goes offline.
