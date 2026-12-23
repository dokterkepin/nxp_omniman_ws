# Setting Zero Position via SocketCAN in Ubuntu

## Why SocketCAN?

The official way to configure CyberGear/RobStride motors (set zero position, change IDs, calibrate, etc.) is through the [MotorStudio](https://github.com/RobStride/MotorStudio) desktop app. However, MotorStudio has two major limitations:

1. **Windows only** — it does not run on Ubuntu/Linux, where most robotics projects (ROS2, Isaac Sim, etc.) are developed.
2. **Requires the official RobStride USB-C CAN adapter** — it does not recognize third-party USB-CAN hardware.

Since most robot setups use generic USB-CAN adapters (e.g. STM32-based USB-CAN modules) with Linux's **SocketCAN** interface (`can0`), MotorStudio is simply not usable in these environments.

The solution is to send CAN commands directly from Ubuntu using the `cybergear_socketcan_driver` package, which communicates with the motors over SocketCAN — no Windows or proprietary hardware needed.

## What is ros2_socketcan?

The `ros2_socketcan` package provides ROS2 lifecycle nodes that bridge between Linux SocketCAN and the ROS2 ecosystem. It consists of two nodes:

- **`socket_can_sender_node`** — publishes CAN frames from ROS2 topics to the CAN bus.
- **`socket_can_receiver_node`** — receives CAN frames from the CAN bus and publishes them as ROS2 topics.

The `cybergear_socketcan_driver` depends on `ros2_socketcan` to send and receive CAN frames to/from the CyberGear motors. These lifecycle nodes must be configured and activated before the driver can communicate with the hardware.

## How to Set Zero Position

### 1. Bring up SocketCAN interface

```bash
sudo ip link set can_arm up type can bitrate 1000000
```

### 2. Launch and activate ros2_socketcan nodes

Run the sender and receiver nodes:

```bash
ros2 run ros2_socketcan socket_can_sender_node_exe --ros-args -p interface:=can_arm
ros2 run ros2_socketcan socket_can_receiver_node_exe --ros-args -p interface:=can_arm
```

Then configure and activate both lifecycle nodes:

```bash
ros2 lifecycle set /socket_can_sender_node configure
ros2 lifecycle set /socket_can_sender_node activate
ros2 lifecycle set /socket_can_receiver_node configure
ros2 lifecycle set /socket_can_receiver_node activate
```

Verify both are active:

```bash
ros2 lifecycle get /socket_can_sender_node
ros2 lifecycle get /socket_can_receiver_node
# Both should show: active [3]
```

Activation is lost when a node is stopped. Run `configure` and `activate` again after every restart.

### 3. Launch the cybergear position driver

```bash
ros2 run cybergear_socketcan_driver cybergear_position_driver_node \
  --ros-args -p primary_id:=0 -p device_id:=5 -p joint_name:=shoulder_yaw_joint
```

- `device_id` is the CAN ID of the motor to control.
- `primary_id` is the CAN ID of the host (this computer). The motor replies to it, so it must not match any motor ID. `ros2_control` uses `0`.

| `device_id` | `joint_name` |
|---|---|
| 5 | `shoulder_yaw_joint` |
| 6 | `upper_shoulder_pitch_joint` |
| 7 | `arm_yaw_joint` |
| 8 | `forearm_pitch_joint` |

Then check that the sender is listening to the driver:

```bash
ros2 topic info /to_can_bus
# Subscription count should be 1
```

If it is `0`, your commands never reach the motor, even though the services below still report that they were sent.

### 4. Disable torque and set zero position

**Support the arm first, because it can drop when torque is off.**

Disable torque. This is required before setting the zero position, otherwise the motor will move, which is very dangerous:

```bash
ros2 service call /cybergear_position_driver/enable_torque std_srvs/srv/SetBool "{data: false}"
```

`success=True` only means the message was published. Confirm the motor's state before going on:

```bash
ros2 topic echo /diagnostics 2>/dev/null | grep -A6 'CyberGear Status'
# Control mode should be: reset (press Ctrl+C to stop)
```

Then set the current position as the new zero:

```bash
ros2 service call /cybergear_position_driver/zero_position std_srvs/srv/Trigger "{}"
```

This service replies `success=False` even when it works, because the driver never sets the response. Check the position instead, which should be close to `0.0`:

```bash
ros2 topic echo /cybergear_position_driver/joint_state --once
```

If `ros2_control` is running, restart it now while still supporting the arm.

## Warning: the joint can jump when torque is enabled again

The motor remembers its old target position. Enabling torque does not reset that target to the current position, so the joint drives straight to it, possibly very fast. After zeroing, the same target points to a different physical position.

Keep hands and objects clear of the arm's path before you enable torque, either with `enable_torque` and `{data: true}` or by starting `ros2_control`.
