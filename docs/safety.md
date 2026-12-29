# Arm command and policy safety

Moved from the top-level README. Back to [README](../README.md).

`teleop_safety` sits in front of both muxes. Quest, Android, and browser Connect publish `/cmd_vel/teleop_raw` and `/arm/joint_commands/teleop_raw`, plus `/ohho/heartbeat` (`std_msgs/Empty`, 10 Hz). The node publishes `/cmd_vel/teleop` and `/arm/joint_commands/teleop`. OmniBot ceilings are fixed in code: 0.2 m/s linear, 1.0 rad/s angular, acceleration 0.5 / 0.5 / 2.0, joint steps 0.15 rad via `policy_guard.clamp_joint_deltas`. Those ceilings apply to commands that pass through `teleop_safety`. No parameter or service on that node can raise them. Messages published directly on `/cmd_vel/teleop` or `/arm/joint_commands/teleop` do not pass through the gate. A missing command or heartbeat for 300 ms zeros the base and does not latch. `teleop_safety` starts latched, including after a restart: a new process does not receive an earlier `/emergency_stop`, and a heartbeat does not arm the gate. Base commands stay zero and arm commands are dropped until `/ohho/estop_reset` succeeds. That startup latch reports `reason` `startup` when the connect audit write succeeds. `/emergency_stop` true keeps the latch, sets `reason` to `estop` when that audit write succeeds, and the reset is refused while that input is true. A failed audit write sets `reason` to `audit_failure` and still refuses motion. Publishing false does not clear it. The same stop is latched by both muxes, `mission_planner`, and the Yahboom base node (see [Emergency stop release](#emergency-stop-release)). `/ohho/safety/state` is JSON `{"armed", "latched", "reason"}`. Audit lines go to `~/.ohho/safety/` by default. A non-empty `OHHO_SAFETY_DIR` overrides that directory. The node is started from `omnibot_pi.launch.py`, `robot_vr.launch.py`, `mobile_manipulation.launch.py`, `hybrid_robot.launch.py`, and `sim_teleop.launch.py`. `sim_vr.launch.py` is the Quest camera profile and does not start this node.

`arm_driver_node` drops follower torque when `/emergency_stop` is true (`Torque_Enable` 0) and leaves it off when the stop clears, until a later `/arm/enable` true arrives while the stop is false. An enable message received during the stop does not re-enable torque. If `/arm/joint_commands/out` is silent for `command_timeout_sec` (0.2 s) the driver holds the last accepted joint command and logs that once. Each accepted target is clamped to `joint_min` / `joint_max` and to `max_joint_delta_rad` per cycle. A command that names only some joints holds the others at the last command, or at the measured pose before the first one. A command with no known joint, a name and position count that differ, or a value that is not finite is ignored. Without LeRobot, or when a servo bus does not connect, the driver exits with an error. It simulates only with `simulate:=true`. The shared default is `MAX_JOINT_DELTA_RAD` (0.15 rad) in [`omnibot-ros2/omnibot_arm/scripts/arm_safety.py`](../omnibot-ros2/omnibot_arm/scripts/arm_safety.py). `policy_node` reuses that constant.

A leader arm can drive the follower through the same gate. It is off by default, sends nothing until both arms match, and is untested on hardware. See [leader-teleop.md](leader-teleop.md).

`arm_cmd_mux` forwards one arm source to `/arm/joint_commands/out`. `/arm/joint_commands/teleop` (Quest VR hand IK, the Android app, and the leader arm) is forwarded only while `/control_mode` is `teleop` and no emergency stop is latched, and it is held in `vla`, `nav2`, and `rl_nav`. `/arm/joint_commands/policy` is forwarded only in `vla` or `nav2` when the arm source is `policy`. `/arm/joint_commands` remains a deprecated alias of that policy input for one release and uses the same gate, so it is held in teleop. `/arm/joint_commands/rl` is forwarded only in `rl_nav` when the arm source is `rl_arm`. Emergency stop holds every arm source on that callback, and keeps holding them until `/ohho/estop_reset` succeeds. The mux does not raise a speed or joint cap, and it does not clamp, drop torque, or change the 200 ms hold. `arm_driver_node` still applies those checks on `/arm/joint_commands/out`.

In `policy_node`, inference guards enforce that missing or black camera frames (wrist or BEV) refuse publication with a throttled warning, actions from `select_action` taking longer than the policy period (1 / `policy_hz`) are dropped as stale, and arm command deltas are clamped to the same `MAX_JOINT_DELTA_RAD` (0.15 rad/cycle) limit as the driver. `policy_node` publishes `/arm/joint_commands/policy`.

The decisions above are unit-tested without ROS and without the arm (`pytest omnibot-ros2/omnibot_arm/test omnibot-ai-ros2/omnibot_lerobot/test omnibot-ros2/omnibot_bringup/test/test_teleop_default.py omnibot-ros2/omnibot_bringup/test/test_teleop_safety.py omnibot-ros2/omnibot_bringup/test/test_stop_latch.py`). Feetech bus writes, `ros2 launch`, and real model inference on hardware were not run for this behavior. Position servos only; there is no force control.

## Emergency stop release

No control method moves the robot after an emergency stop until `/ohho/estop_reset` succeeds. Publishing `/emergency_stop` false only says that the button was let go.

[`StopLatch`](../omnibot-ros2/omnibot_hybrid/omnibot_hybrid/stop_latch.py) holds the stop in `cmd_vel_mux`, `arm_cmd_mux`, `mission_planner`, and `yahboom_controller_node`. It latches on `/emergency_stop` true, or on `/ohho/safety/state` with `latched` true and `reason` `estop`, so a node that starts after the stop also holds. It releases when `/emergency_stop` is false and `teleop_safety` has reported its latch going from set to clear. The `startup` latch covers hand driving only.

- **Muxes.** The stop puts the mode back to `teleop`, and autonomous modes are refused until the reset. After the reset a person has to select the mode again.
- **`mission_planner`.** The stop ends the mission, cancels every Nav2 goal, disables the policy, and refuses new missions until the reset.
- **`yahboom_controller_node`.** The joystick reaches this node without a mux, so it latches here too. Commands that arrive during the stop are dropped, and the sticks must return to idle after the reset.
- **Agent harness.** Goals that were waiting when the stop arrived are cancelled.

To reset:

```bash
ros2 topic pub --once /emergency_stop std_msgs/msg/Bool "data: false"
ros2 service call /ohho/estop_reset std_srvs/srv/Trigger
```

The reset needs `teleop_safety`. A launch that starts one of these nodes without it, such as `yahboom_base_control.launch.py`, `policy_inference.launch.py`, or `rl_inference.launch.py` on its own, stays stopped until that node is restarted. `sim.launch.py` starts none of these nodes: its ros2_control adapter still resumes when `/emergency_stop` goes false.

## cmd_vel source staleness (OHH-195)

`StreamGate` in [`omnibot-ros2/omnibot_hybrid/omnibot_hybrid/stream_gate.py`](../omnibot-ros2/omnibot_hybrid/omnibot_hybrid/stream_gate.py) is the base-velocity gate behind `cmd_vel_mux`. It forwards only the active source (`teleop`, `nav2`, `vla`, `rl_nav`) and publishes one zero Twist on a mode change or a rising `/emergency_stop`. Parameter `source_timeout_s` defaults to 0.3 s. A smaller positive value is kept. A value above 0.3 s is clamped to 0.3 s and a warning is logged. Zero, negative, and non-numeric values keep 0.3 s and log a warning, so the watchdog stays armed. The clock is `time.monotonic`, so a stalled ROS sim clock cannot freeze it.

After the mux forwards a command from the active source, a 0.05 s timer (`SOURCE_STALE_TICK_S` in [`cmd_vel_mux.py`](../omnibot-ros2/omnibot_hybrid/omnibot_hybrid/cmd_vel_mux.py)) checks that source. The first check at or after the timeout publishes one zero Twist on `/cmd_vel/out` and logs that once. Later checks in the same silence do not publish again. A new forwarded command starts the window over. Silence before the first forwarded command does not publish. A command on an inactive source does not refresh the active source. The zero therefore goes out no later than `source_timeout_s` plus one timer tick after the last forwarded command.

### Yahboom driver command timeout

The base node on the robot is [`yahboom_controller_node.py`](../omnibot-ros2/omnibot_driver/scripts/yahboom_controller_node.py). `cmd_vel_callback` stores the latest Twist, and `send_motion_command` sends that stored Twist on every control tick (update timer 0.05 s). The stored Twist keeps going out until a later Twist, an emergency stop (which also drops commands that arrive while it is latched), or the joystick watchdog replaces it. That watchdog is `_JOY_TIMEOUT_S = 0.5`. It zeros velocity after `/joy` has arrived at least once and then stays silent for 0.5 s. With no `/joy` ever (VR over rosbridge), the watchdog stays disarmed and the stored Twist keeps being sent. Speed clamps in this node are 0.12 m/s and 0.5 rad/s.

[`YahboomDriverNode`](../yahboom-python-driver/yahboom_ros2/driver_node.py) in `yahboom-python-driver` stores `/cmd_vel` and resends it at `update_hz` (default 20 Hz). The `timeout=1.0` passed to `serial.Serial` is the pyserial read timeout. Clamps there are `max_linear_vel` (default 0.5 m/s) and `max_angular_vel` (default 2.0 rad/s).

These driver facts are from the source. They were not checked on the physical base.

`arm_sim_driver_node` is the Gazebo path. It calls the same `ArmSafety` object rather than a second copy of the limits, the 0.15 rad cap, the 0.2 s timeout, or the e-stop latch. On `/emergency_stop` true it rejects new `/arm/joint_commands/out` targets and publishes the measured joint pose once. The ros2_control adapter forwards that pose to the arm joint trajectory controller so the joints hold. Clearing the stop leaves commands rejected until `/arm/enable` true while the stop is clear. The URDF revolute stops stay the SO-101 calibration values; they are not widened to the software limits in `arm_params.yaml`.
