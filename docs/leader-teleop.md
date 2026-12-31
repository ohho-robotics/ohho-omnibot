# Leader arm teleop

Move a leader SO-101 by hand and the follower on the robot copies it. Off by default. Back to [README](../README.md).

**Not tested on hardware.** It has run only against fake servos, in unit tests and in ROS 2 Jazzy with `arm.launch.py`, `teleop_safety`, and `arm_cmd_mux`. Do the [checks that still need the arm](../omnibot-ros2/omnibot_arm/CALIBRATION.md#checks-that-still-need-the-arm) first. A wrong joint zero or direction moves the follower the wrong way.

## Path

```text
leader arm → arm_driver_node → /arm/leader_states → leader_teleop_node
  → /arm/joint_commands/teleop_raw → teleop_safety
  → /arm/joint_commands/teleop → arm_cmd_mux
  → /arm/joint_commands/out → arm_driver_node → follower arm
```

`leader_teleop_node` only holds commands back. Joint limits, the 0.15 rad step, the timeouts, the emergency stop, and the muxes are unchanged and still apply after it.

## Before you start

- Install LeRobot on the robot: `./scripts/setup_pi.sh --arm`. It uses its own environment, because a system-wide `pip install` of LeRobot 0.3.3 fails on Ubuntu 24.04. Load it with `source scripts/robot_env.sh`.
- Set `follower_port` and `leader_port` in [`arm_params.yaml`](../omnibot-ros2/omnibot_arm/config/arm_params.yaml). Swapped ports make the hand-held arm the one that moves.
- Load the follower calibration. The driver uses one `home_ticks` list for both arms, so a leader calibrated differently reads with an offset.
- Disconnect other arm teleop clients. Two clients on `/arm/joint_commands/teleop_raw` would fight each other.

## Start

```bash
ros2 launch omnibot_bringup mobile_manipulation.launch.py robot_id:=<id> leader_follow:=true
```

`teleop_safety` needs `/ohho/heartbeat`. A connected headset, phone, or browser sends it. With none of them connected, add `leader_heartbeat:=true`. It sends the heartbeat only while the leader arm is being read. The heartbeat also arms base driving, so leave it off when another client is connected. Otherwise losing that client would no longer stop the base.

Hold the follower while you turn torque on, then release the safety latch:

```bash
ros2 topic pub --once /arm/enable std_msgs/msg/Bool "data: true"
ros2 service call /ohho/estop_reset std_srvs/srv/Trigger
```

The driver does not turn torque on at start, so the first command is needed after every power-up.

Move the leader to the follower's pose and hold it there. Following starts once every joint has matched within `start_tolerance_rad` (0.1 rad, never above 0.15) for one second. Until then the log names the joints that are apart.

## When it stops

Following stops on any of these, and the poses must match again before it restarts:

- `teleop_safety` is not armed, or an emergency stop is active. After an emergency stop, `/arm/enable` is needed again too.
- `/arm/enable` false.
- `/control_mode` is not `teleop`.
- Either arm has not been read for 0.2 s.
- The follower is more than 0.5 rad behind the leader. The gripper is exempt, because it stops on the object it holds.

Commands go out at 20 Hz at most. The 0.15 rad limit is per message, so this keeps the commanded speed to about 3 rad/s although the leader is read at 100 Hz.

## Known limits

- `arm.launch.py` has the same arguments but starts neither `teleop_safety` nor `arm_cmd_mux`, so on its own nothing moves.
- `lerobot_record.launch.py` does not start those two nodes either. It records a leader arm but does not make the follower copy it.
- The driver's timer follows the system clock. If that clock is set back, for example by a network time correction, both arms stop being read until it catches up. Following stops and must be matched again.
