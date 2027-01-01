# Arm command and policy safety

Moved from the top-level README. Back to [README](../README.md).

`teleop_safety` sits in front of both muxes. Quest, Android, and browser Connect publish `/cmd_vel/teleop_raw` and `/arm/joint_commands/teleop_raw`, plus `/ohho/heartbeat` (`std_msgs/Empty`, 10 Hz). The node publishes `/cmd_vel/teleop` and `/arm/joint_commands/teleop`. OmniBot ceilings are fixed in code: 0.2 m/s linear, 1.0 rad/s angular, acceleration 0.5 / 0.5 / 2.0, joint steps 0.15 rad via `policy_guard.clamp_joint_deltas`. Those ceilings apply to commands that pass through `teleop_safety`. No parameter or service on that node can raise them. Messages published directly on `/cmd_vel/teleop` or `/arm/joint_commands/teleop` do not pass through the gate. A missing command or heartbeat for 300 ms zeros the base and does not latch. The 300 ms run from when the message was sent on the robot's ROS network, so commands that a dead client left in a queue do not restart them, and the zero is published before the trip is logged or audited. `teleop_safety` starts latched, including after a restart: a new process does not receive an earlier `/emergency_stop`, and a heartbeat does not arm the gate. Base commands stay zero and arm commands are dropped until `/ohho/estop_reset` succeeds. That startup latch reports `reason` `startup` when the connect audit write succeeds. `/emergency_stop` true keeps the latch, sets `reason` to `estop` when that audit write succeeds, and the reset is refused while that input is true. A failed audit write sets `reason` to `audit_failure` and still refuses motion. Publishing false does not clear it. The same stop is latched by both muxes, `mission_planner`, and the Yahboom base node (see [Emergency stop release](#emergency-stop-release)). `/ohho/safety/state` is JSON `{"armed", "latched", "reason"}`. Audit lines go to `~/.ohho/safety/` by default. A non-empty `OHHO_SAFETY_DIR` overrides that directory. The node is started from `omnibot_pi.launch.py`, `robot_vr.launch.py`, `mobile_manipulation.launch.py`, `hybrid_robot.launch.py`, and `sim_teleop.launch.py`. `sim_vr.launch.py` is the Quest camera profile and does not start this node.

`arm_driver_node` drops follower torque when `/emergency_stop` is true (`Torque_Enable` 0) and leaves it off when the stop clears, until a later `/arm/enable` true arrives while the stop is false. An enable message received during the stop does not re-enable torque. If `/arm/joint_commands/out` is silent for `command_timeout_sec` (0.2 s) the driver holds the last accepted joint command and logs that once. Each accepted target is clamped to `joint_min` / `joint_max` and to `max_joint_delta_rad` per cycle. A command that names only some joints holds the others at the last command, or at the measured pose before the first one. A command with no known joint, a name and position count that differ, or a value that is not finite is ignored. Without LeRobot, or when a servo bus does not connect, the driver exits with an error. It simulates only with `simulate:=true`. The shared default is `MAX_JOINT_DELTA_RAD` (0.15 rad) in [`omnibot-ros2/omnibot_arm/scripts/arm_safety.py`](../omnibot-ros2/omnibot_arm/scripts/arm_safety.py). `policy_node` reuses that constant.

A leader arm can drive the follower through the same gate. It is off by default, sends nothing until both arms match, and is untested on hardware. See [leader-teleop.md](leader-teleop.md).

`arm_cmd_mux` forwards one arm source to `/arm/joint_commands/out`. `/arm/joint_commands/teleop` (Quest VR hand IK, the Android app, and the leader arm) is forwarded only while `/control_mode` is `teleop` and no emergency stop is latched, and it is held in `vla`, `nav2`, and `rl_nav`. `/arm/joint_commands/policy` is forwarded only in `vla` or `nav2` when the arm source is `policy`. `/arm/joint_commands` remains a deprecated alias of that policy input for one release and uses the same gate, so it is held in teleop. `/arm/joint_commands/rl` is forwarded only in `rl_nav` when the arm source is `rl_arm`. Emergency stop holds every arm source on that callback, and keeps holding them until `/ohho/estop_reset` succeeds. The mux does not raise a speed or joint cap, and it does not clamp, drop torque, or change the 200 ms hold. `arm_driver_node` still applies those checks on `/arm/joint_commands/out`.

In `policy_node`, inference guards enforce that missing or black camera frames (wrist or BEV) refuse publication with a throttled warning, actions from `select_action` taking longer than the policy period (1 / `policy_hz`) are dropped as stale, and arm command deltas are clamped to the same `MAX_JOINT_DELTA_RAD` (0.15 rad/cycle) limit as the driver. `policy_node` publishes `/arm/joint_commands/policy`.

The decisions above are unit-tested without ROS and without the arm (`pytest omnibot-ros2/omnibot_arm/test omnibot-ai-ros2/omnibot_lerobot/test omnibot-ros2/omnibot_bringup/test/test_teleop_default.py omnibot-ros2/omnibot_bringup/test/test_teleop_safety.py omnibot-ros2/omnibot_bringup/test/test_stop_latch.py omnibot-ros2/omnibot_bringup/test/test_separate_control.py`). Feetech bus writes, `ros2 launch`, and real model inference on hardware were not run for this behavior. Position servos only; there is no force control.

## Emergency stop release

No control method moves the robot after an emergency stop until `/ohho/estop_reset` succeeds. Publishing `/emergency_stop` false only says that the button was let go.

[`StopLatch`](../omnibot-ros2/omnibot_hybrid/omnibot_hybrid/stop_latch.py) holds the stop in `cmd_vel_mux`, `arm_cmd_mux`, `mission_planner`, and `yahboom_controller_node`. It latches on `/emergency_stop` true, or on `/ohho/safety/state` with `latched` true and `reason` `estop`, so a node that starts after the stop also holds. It releases when `/emergency_stop` is false and `teleop_safety` has reported its latch going from set to clear. The `startup` latch covers hand driving only.

- **Muxes.** The stop puts the mode back to `teleop`, and autonomous modes are refused until the reset. After the reset a person has to select the mode again.
- **`mission_planner`.** The stop ends the mission, cancels every Nav2 goal, disables the policy, and refuses new missions until the reset.
- **`yahboom_controller_node`.** The joystick reaches this node without a mux, so it latches here too. Commands that arrive during the stop are dropped, and the sticks must return to idle after the reset.
- **`autonomy_manager`.** The stop pauses the task. The reset does not resume it: a person switches the arm motors back on (`/arm/enable`) and resumes. See [autonomy.md](autonomy.md).
- **Agent harness.** Goals that were waiting when the stop arrived are cancelled.

To reset:

```bash
ros2 topic pub --once /emergency_stop std_msgs/msg/Bool "data: false"
ros2 service call /ohho/estop_reset std_srvs/srv/Trigger
```

The reset needs `teleop_safety`. A launch that starts one of these nodes without it, such as `yahboom_base_control.launch.py`, `policy_inference.launch.py`, or `rl_inference.launch.py` on its own, stays stopped until that node is restarted. `sim.launch.py` starts none of these nodes: its ros2_control adapter still resumes when `/emergency_stop` goes false.

## Xbox controller

`omnibot_pi.launch.py` reads the controller but forwards it only in mode `xbox`, through `cmd_vel_mux` like every other source. `xbox_drive` sends nothing until everything on the controller has been let go once after the mode was selected, and again after the controller was lost. It obeys the `teleop_safety` stop, including the one at start-up, but not its heartbeat or speed limits: the controller talks to the Pi directly, `xbox_drive` stops the base after 0.3 s without `/joy`, and the top speed is 0.12 m/s per input.

Launches without a mux (`robot_with_joy.launch.py`, `bringup_with_xbox.launch.py`) still let the driver read `/joy` itself. There, a controller that has been used blocks every other source.

## Separate base and arm control

`/control_mode` sets the base and the arm together, as before. Two more topics set one part and leave the other alone:

| Topic | Values |
|---|---|
| `/base/control_mode` | `teleop`, `xbox`, `nav2`, `vla`, `rl_nav`, `hold` |
| `/arm/control_mode` | `teleop`, `policy`, `rl_arm`, `moveit`, `hold` |

`hold` passes no commands for that part. The next `/control_mode` message puts both parts back together. An emergency stop puts both parts in `teleop`, and only `teleop` and `hold` are accepted until the reset. The modes in effect are on `/control_mode/active` (base) and `/arm/control_mode/active` (arm). `/arm/cmd_mode` only chooses between `policy` and `rl_arm` for the paired modes.

While the parts have separate modes, the arm limits the base. `cmd_vel_mux` publishes the limit on `/base/limit/active`:

| Limit | When | Effect |
|---|---|---|
| `locked` | The arm got a command in the last 0.5 s and is outside its carry pose, or `/arm/activity` is older than 0.5 s | The base is zeroed at once and held |
| `slow` | Any other time | At most 0.10 m/s and 0.50 rad/s, in the same direction |
| `free` | Both parts are hand-driven, or both follow `/control_mode` | The usual limits |

If only one mux received a mode message, the modes differ in fact and the same limits apply. The carry poses are the `carry` and `carry_level` states in [`mecanum_bot.srdf`](../omnibot-ros2/omnibot_moveit_config/config/mecanum_bot.srdf), within 0.15 rad per joint. `carry_level` keeps an upright cup level. In both, the fingers stay above the lidar beam. The gripper may be in any position.

MoveIt moves the arm only in arm mode `moveit`. `moveit_arm_gate` serves MoveIt's trajectory actions and streams them on `/arm/joint_commands/moveit` through `arm_cmd_mux`. A mode change or a stop ends the running trajectory, and it does not resume.

## One person in control

A client can claim control. Until it lets go, `teleop_safety` accepts driving, arm, mode and mission commands from that client only.

1. Publish `{"action": "claim", "client": "<id>", "name": "<label>"}` on `/ohho/control/request`. `take` takes over from someone else. `release` lets go.
2. Read `client` and `ticket` from `/ohho/control/state` (latched). The claim worked when `client` is your own id.
3. Publish commands on `/ohho/control/command` with the ticket and a `seq` that goes up every time: `{"client", "ticket", "seq", "twist": [vx, vy, wz], "joints": {"arm_...": rad}, "mode", "base", "arm", "mission"}`. Everything after `seq` is optional. A command with one bad field is ignored as a whole.

- **Old commands.** A wrong ticket, or a `seq` that is not higher than the last one, is ignored.
- **Silence.** Hand driving stops after 300 ms, as without control. After 10 s of silence control is free again. A command with no optional fields keeps control.
- **Take-over.** Hand driving is zeroed and no mode changes. The new stick has to be at rest once before it moves the base.
- **While someone is in control.** `/control_mode`, `/base/control_mode`, `/arm/control_mode`, `/arm/cmd_mode`, `/mission/command`, and the raw teleop and heartbeat topics are ignored. That includes missions from the agent.
- **Anyone can stop.** `/emergency_stop` and `/mission/cancel` always work, for everyone. `/ohho/estop_reset` has no client id, so anyone can also call it.
- **Nobody in control.** Every existing topic works as before.

The ticket keeps well-behaved clients from getting in each other's way. It is not a password: any client on the ROS network can read it. Access to the robot is still decided by the gateway and the network.

These rules are unit-tested, and [`test_drive_while_moveit_holds.py`](../omnibot-ros2/omnibot_moveit_config/test/test_drive_while_moveit_holds.py) runs them in Gazebo in the `sim-smoke` job. They have not run on a real robot.

## cmd_vel source staleness (OHH-195)

`StreamGate` in [`omnibot-ros2/omnibot_hybrid/omnibot_hybrid/stream_gate.py`](../omnibot-ros2/omnibot_hybrid/omnibot_hybrid/stream_gate.py) is the base-velocity gate behind `cmd_vel_mux`. It forwards only the active source (`teleop`, `xbox`, `nav2`, `vla`, `rl_nav`) and publishes one zero Twist on a mode change or a rising `/emergency_stop`. Parameter `source_timeout_s` defaults to 0.3 s. A smaller positive value is kept. A value above 0.3 s is clamped to 0.3 s and a warning is logged. Zero, negative, and non-numeric values keep 0.3 s and log a warning, so the watchdog stays armed. The clock is `time.monotonic`, so a stalled ROS sim clock cannot freeze it.

After the mux forwards a command from the active source, a 0.05 s timer (`SOURCE_STALE_TICK_S` in [`cmd_vel_mux.py`](../omnibot-ros2/omnibot_hybrid/omnibot_hybrid/cmd_vel_mux.py)) checks that source. The first check at or after the timeout publishes one zero Twist on `/cmd_vel/out` and logs that once. Later checks in the same silence do not publish again. A new forwarded command starts the window over. Silence before the first forwarded command does not publish. A command on an inactive source does not refresh the active source. The zero therefore goes out no later than `source_timeout_s` plus one timer tick after the last forwarded command.

### Yahboom driver command timeout

The base node on the robot is [`yahboom_controller_node.py`](../omnibot-ros2/omnibot_driver/scripts/yahboom_controller_node.py). `cmd_vel_callback` stores the latest Twist, and `send_motion_command` sends that stored Twist on every control tick (update timer 0.05 s). A zero Twist that arrives while the board is moving is also sent from the callback, so a stop does not wait for the next tick. The stored Twist keeps going out until a later Twist, an emergency stop (which also drops commands that arrive while it is latched), or the joystick watchdog replaces it. That watchdog is `_JOY_TIMEOUT_S = 0.5`. It zeros velocity after `/joy` has arrived at least once and then stays silent for 0.5 s. With no `/joy` ever (VR over rosbridge), the watchdog stays disarmed and the stored Twist keeps being sent. Speed clamps in this node are 0.12 m/s and 0.5 rad/s.

[`YahboomDriverNode`](../yahboom-python-driver/yahboom_ros2/driver_node.py) in `yahboom-python-driver` stores `/cmd_vel` and resends it at `update_hz` (default 20 Hz). The `timeout=1.0` passed to `serial.Serial` is the pyserial read timeout. Clamps there are `max_linear_vel` (default 0.5 m/s) and `max_angular_vel` (default 2.0 rad/s).

These driver facts are from the source. They were not checked on the physical base.

`arm_sim_driver_node` is the Gazebo path. It calls the same `ArmSafety` object rather than a second copy of the limits, the 0.15 rad cap, the 0.2 s timeout, or the e-stop latch. On `/emergency_stop` true it rejects new `/arm/joint_commands/out` targets and publishes the measured joint pose once. The ros2_control adapter forwards that pose to the arm joint trajectory controller so the joints hold. Clearing the stop leaves commands rejected until `/arm/enable` true while the stop is clear. The URDF revolute stops stay the SO-101 calibration values; they are not widened to the software limits in `arm_params.yaml`.
