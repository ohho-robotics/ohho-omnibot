# Autonomy manager

`autonomy_manager` runs a task that uses the base and the arm. It splits the task between them, picks a method for each step, checks the result, and tries the next method when one fails.

```bash
ros2 launch omnibot_autonomy sim_cup_task.launch.py
ros2 topic pub --once /mission/command std_msgs/msg/String "data: autonomy start cup"
ros2 topic echo /ohho/autonomy/log
```

## How it decides

1. Each step names its action and, if it matters, its methods in order. See [`cup.json`](../omnibot-ros2/omnibot_autonomy/config/plans/cup.json).
2. A method must pass its checks first: it is running, it can do the action, and it is proven on this robot.
3. The first method that passes is used. The choice and its reason go to `/ohho/autonomy/log`.
4. If it fails, the part holds still and the next method is tried. When none is left, a person is asked.

| Part | Methods |
|---|---|
| Base | `nav2`, `rl_nav` |
| Arm | `moveit`, `policy`, `rl_arm` |

`/ohho/autonomy/state` lists every method in `methods` (`key`, `name`, `part`, `ready`, `why`, `proven`), and the learned model in memory in `model` (`type`, `checkpoint`). `policy` runs any model `policy_node` can load, so its name carries the model, for example `Learned policy (ACT)`.

`pick_warning` in the same message is what the world model says about the running pick: `warning`, `risk`, `limit` and `warned_at_s`, or null when nothing is watching. It is for people to read. The manager does not act on it. See the [world_engine guide](../omnibot-ai-engines/world_engine/README.md).

The base and the arm work at the same time only while the arm is in a carry pose. `cmd_vel_mux` enforces that as well, see [safety.md](safety.md#separate-base-and-arm-control).

A method that is not proven runs in simulation only. On a robot, list the proven ones in the `proven_methods` parameter. The list is empty by default, so nothing runs.

## Commands

Send text on `/mission/command`, or in the `mission` field while someone is in control. `/mission/cancel` ends the task, for everyone.

| Command | Effect |
|---|---|
| `autonomy start <plan>`, `autonomy run <json>` | Start a plan by name, or one in the message |
| `autonomy pause`, `resume`, `end` | Hold still, go on, or stop the task |
| `autonomy retry`, `skip`, `done` | Answer a question about a step |
| `autonomy take base\|arm`, `give base\|arm` | A person drives that part, or hands it back |
| `autonomy use base\|arm <method>` | Choose the method |
| `autonomy pick base\|arm auto\|ask\|choose` | Pick by itself, ask first, or wait for a choice |
| `autonomy link finish\|stop\|carry_on` | What to do when the person's connection is lost |
| `autonomy failure ask\|end` | What to do when every method failed |

After a task both parts are left in `hold`. Select `teleop` to drive.

An emergency stop pauses the task and cuts the arm's motor power. To go on: `/ohho/estop_reset`, `/arm/enable` true, then `autonomy resume`.

## Checks

```bash
python -m pytest omnibot-ros2/omnibot_autonomy/test
launch_test omnibot-ros2/omnibot_autonomy/test/cup_task_sim.py
```

The second one runs in Gazebo (`cup-task` job). It presses the emergency stop during a drive, makes the first try at the cup fail, and checks that the cup ends up standing on the desk stand.

## Limits

- `rl_arm` stays unavailable: it needs `/rl_arm/place_pose`, and nothing in this launch publishes it.
- It has run in Gazebo only, never on a real robot. No robot launch file starts it.
- In the simulation, the cup's position comes from Gazebo, not from a camera. `policy` in the test is a stand-in that closes the gripper on air.
- The stands are 28 cm high. The arm cannot reach the apartment's desk (76 cm) or counter.
- The cup is put down as exactly as the robot knows its own position. In Gazebo that was 1 to 7 cm from the target, because the map has 5 cm cells. The "stands 1 cm from the target" check uses the same position, so it cannot see that error.
- The lidar looks over anything lower than 32 cm. The final approach avoids low surfaces only if they are in the plan.
