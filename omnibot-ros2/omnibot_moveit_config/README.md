# omnibot_moveit_config

MoveIt 2 configuration for the SO-101 arm and gripper on the OmniBot. The mecanum base is a fixed virtual joint (`world` → `base_footprint`). In the demo, plans go straight to the ros2_control controllers in `omnibot_bringup`. On the robot they go through `arm_cmd_mux`.

The arm has 5 DOF. `config/kinematics.yaml` sets `position_only_ik` on the `arm` group. That is the Cartesian goal mode: the solver matches the tool position. Pilz `LIN` still takes a pose. The orientation tolerance stays loose, and the tool position is the constraint that is solved.

The gripper group is the single `arm_gripper` joint. Pilz `CommandPlanner` will not plan a group that has no IK solver, so the same file loads KDL for `gripper` with `position_only_ik` false. Gripper PTP still uses the joint target. The solver only has to initialize.

## Demo

Mock hardware, `move_group`, and RViz:

```bash
ros2 launch omnibot_moveit_config demo.launch.py
```

`rviz:=false` is the headless path. `gz:=true` starts Gazebo Harmonic with `gz_ros2_control` instead of the mock `ros2_control_node`. `gui:=true` opens the Gazebo window.

## Robot

Use a launch that runs `teleop_safety` and `arm_cmd_mux`, such as `robot_vr.launch.py`. `robot.launch.py` alone has neither, so MoveIt can plan with it but not move the arm. Then give the arm to MoveIt:

```bash
ros2 launch omnibot_bringup robot_vr.launch.py
ros2 launch omnibot_moveit_config move_group.launch.py
ros2 topic pub --once /arm/control_mode std_msgs/msg/String "data: moveit"
```

`moveit_arm_gate`, started by this launch, refuses goals in any other arm mode and ends the running one on an emergency stop. The `carry` and `carry_level` states fold the arm for driving (`carry_level` keeps a cup upright); the base moves slowly there and is locked while the arm works anywhere else. See [safety.md](../../docs/safety.md#separate-base-and-arm-control). This has run in Gazebo, not on a real robot.

`fixed_base:=false` leaves out the fixed `world` → `base_footprint` transform. Use it when odometry already places the base. `move_group.launch.py` uses the hardware URDF (`use_mock:=false`, `use_sim:=false`). `rsp:=true` also starts `robot_state_publisher` when that node is not already running.

## Planners

The default pipeline is `ompl` and the default planner is `RRTConnect`. The other pipeline is `pilz_industrial_motion_planner` with planners `PTP`, `LIN`, and `CIRC`. The RViz MotionPlanning panel uses those names. On `/move_action` they are `pipeline_id` and `planner_id`.

| Launch | Arm action | Gripper action (`ParallelGripperCommand`) |
|---|---|---|
| `move_group.launch.py` | `/moveit_arm/follow_joint_trajectory` | `/moveit_gripper/gripper_cmd` |
| `demo.launch.py` | `/arm_joint_trajectory_controller/follow_joint_trajectory` | `/gripper_controller/gripper_cmd` |

## Checks

```bash
python -m pytest omnibot-ros2/omnibot_moveit_config/test/test_moveit_config_files.py
```

That parses the SRDF and the YAML. The plan-and-execute launch test runs in the colcon `ros` job (`demo.launch.py rviz:=false gz:=false`). `test_drive_while_moveit_holds.py` drives the base while MoveIt holds the arm, in Gazebo, in the `sim-smoke` job.
