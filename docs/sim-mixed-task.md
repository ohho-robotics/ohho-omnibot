# Sim mixed task (OHH-588)

One task graph in headless Gazebo: drive to the kitchen waypoint, drive to the
pick-table approach, run a VLA policy through the existing arm and base muxes,
then drive to the desk waypoint. Each subtask publishes `queued`, `running`,
and a terminal status on `/ohho/mission/events`. A failure publishes one
`replan_request` on `/ohho/mission/replan` and later subtasks are skipped.

This is simulation only. `sim_mixed_task.launch.py` includes `sim.launch.py`
(`world:=apartment`, `pick_place:=true`, `vr:=true`, `gui:=false`,
`cmd_vel_from_mux:=true`) plus the apartment Nav2 stack. It refuses to start
unless `use_sim_time` is true, `gui` is false, `ROS_LOCALHOST_ONLY=1`, and
`ROS_DOMAIN_ID` is a canonical integer from 0 to 232 other than 30. It does
not start a hardware bringup and it does not set `OHHO_ARM_HARDWARE`.
`run_mission` defaults to false, so a bare launch leaves the policy disabled.

The example graph is `omnibot_lerobot/config/mixed_task_kitchen_pick.json`.

## Why the pick is not the kitchen waypoint

The scored cube sits on the pick table spawned by `pick_place:=true`. The
table centre is `(0.20, 1.15)` and the table body is 0.90 m by 0.55 m. The
kitchen waypoint is `(-1.9, 0.7)`. That is 2.15 m from the table centre and
about 1.66 m from the nearest corner, so the arm cannot pick from the kitchen
pose. The graph therefore has a separate `nav2` subtask, `approach-pick`,
whose pose is the VLA eval spawn in front of the table: `(0.20, 1.6575)` with
yaw `-pi/2`. The robot itself still spawns at the map origin `(0, 0, 0)` so
AMCL matches the apartment map.

The return goal is the `desk` waypoint `(2.55, -0.45)`, the named waypoint
nearest the desk model at `(2.55, 0.4)`. The spawn pose is farther from that
desk than the desk waypoint is.

## What each backend reports

| Backend | Result |
| --- | --- |
| `nav2` | `done` with reason `succeeded` when `NavigateToPose` reports status 4. Otherwise `failed` with `aborted`, `timeout`, or `rejected`. One abort that happens before the base moves 0.05 m is retried once. The Nav2 time limit is simulation time. |
| `vla` | `done` only when `cube_in_bin` from `scripts/eval_pick_place.py` is true. Any other end state is `failed` (`timeout`, `pose_unread`, `policy did not load`, `joint delta guard mismatch`, `scene not ready`). The time budget is wall time. The policy is enabled only after `/policy/runtime` reports a loaded, non-dummy adapter whose `max_joint_delta_rad` is 0.15, and only after `/clock`, the camera frames, and the cube and bin poses are readable. |
| anything else (`rl_nav`, `native_nav`, ...) | `failed` with the message `backend unavailable`. |

Headset Start order, unchanged from the VLA eval: `/policy/task`, then
`/policy/enable` true, then `/arm/cmd_mode` `policy`, then `/control_mode`
`vla`. Stop order: `/control_mode` `teleop`, `/policy/enable` false, zero
`/cmd_vel/vla`, restore the arm mode, and zero `/cmd_vel`. The dispatcher
retries that stop until `/control_mode/active` is `teleop` and
`/policy/enable` is false, including when a subtask fails or the process is
interrupted. `teleop_safety`, `cmd_vel_mux`, `arm_cmd_mux`, `PolicyGuard`, and
e-stop are not modified. `MAX_JOINT_DELTA_RAD` stays 0.15.

## CPU Gazebo

`reference_linear` is a plumbing check. A terminal status is the result. It
is not task success, even if the cube happens to land in the bin.

```bash
export OMNIBOT_MISSION_SIM=1
export ROS_LOCALHOST_ONLY=1
export ROS_DOMAIN_ID=158
export LIBGL_ALWAYS_SOFTWARE=1
export GALLIUM_DRIVER=llvmpipe
export QT_QPA_PLATFORM=offscreen
export MESA_GL_VERSION_OVERRIDE=3.3
unset OHHO_ARM_HARDWARE
unset CYCLONEDDS_URI
export OMNIBOT_AI_ENGINES="$PWD/omnibot-ai-engines"
export PYTHONPATH="$OMNIBOT_AI_ENGINES${PYTHONPATH:+:$PYTHONPATH}"

python3 -m pytest omnibot-ai-ros2/omnibot_lerobot/test/test_sim_mission_dispatch.py -q
python3 -m pytest omnibot-ai-ros2/omnibot_lerobot/test/test_sim_mission_sim.py -q -s
```

The default nav budget is 180 simulation seconds. That value is
`NAV_TIMEOUT_S` in `sim_mission_runner.py`. The launch argument
`nav_timeout_s` and the dispatcher parameter both take it. The example graph
leaves every nav leg on that budget. The sim test launches with a 25 s budget
so the plumbing check stays inside the CI job:

```bash
ros2 launch omnibot_lerobot sim_mixed_task.launch.py \
  run_mission:=true \
  model_type:=reference_linear \
  checkpoint:=reference_linear \
  device:=cpu \
  nav_timeout_s:=25 \
  vla_timeout_s:=8 \
  ready_timeout_s:=300 \
  pick_place_seed:=588 \
  use_sim_time:=true \
  gui:=false
```

CI is `.github/workflows/sim-mission.yml` (`ubuntu-24.04`,
`ros:jazzy-ros-base-noble`, llvmpipe, 60 minutes, domain 158).

## GPU

Three runs of the example graph with SmolVLA (`lerobot/smolvla_base`, `device:=cuda`).
Containers are named `ohh588-run1`, `ohh588-run2`, and `ohh588-run3`. Remove only
those containers when the runs finish.

`omnibot-sim:test` does not contain the SmolVLA stack or `controller_manager`.
The evidence runs used a local image committed from that base after installing
`ros-jazzy-controller-manager`, `ros-jazzy-joint-state-broadcaster`,
`ros-jazzy-joint-trajectory-controller`, `ros-jazzy-ros2-controllers`, and
`ros-jazzy-gz-ros2-control`. A Docker volume mounted at `/opt/ohh588` held the
colcon overlay and a Python prefix pinned to numpy 1.26.4, torch 2.11.0+cu128,
lerobot 0.4.1, timm 0.9.16, transformers 4.57.1, tokenizers 0.22.1, pyarrow
18.1.0, pandas 2.2.3, and num2words 0.5.14. NumPy stays on 1.26.4 because this
image's `cv_bridge` was built against NumPy 1.x. A `ohh588.pth` file in the
system `dist-packages` adds `/opt/ohh588/py` so `policy_node` can import SmolVLA.

```bash
docker run --name ohh588-run1 --gpus all --user root \
  -e NVIDIA_VISIBLE_DEVICES=all \
  -e NVIDIA_DRIVER_CAPABILITIES=all \
  -e ROS_LOCALHOST_ONLY=1 \
  -e ROS_DOMAIN_ID=158 \
  -e OMNIBOT_GIT_SHA="$(git rev-parse HEAD)" \
  -v "$PWD":/work \
  -v "${HF_HOME:-$HOME/.cache/huggingface}":/hf \
  -v ohh588-opt:/opt/ohh588 \
  ohh588-sim:local \
  bash -c 'set -o pipefail
    export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=158
    export HF_HOME=/hf HUGGINGFACE_HUB_CACHE=/hf/hub
    export OMNIBOT_AI_ENGINES=/work/omnibot-ai-engines
    unset CYCLONEDDS_URI OHHO_ARM_HARDWARE
    source /opt/ros/jazzy/setup.bash
    source /opt/omnibot/install/setup.bash
    source /opt/ohh588/install/setup.bash
    export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=158
    unset CYCLONEDDS_URI OHHO_ARM_HARDWARE
    export PYTHONPATH="/opt/ohh588/py:${OMNIBOT_AI_ENGINES}${PYTHONPATH:+:$PYTHONPATH}"
    ros2 launch omnibot_lerobot sim_mixed_task.launch.py \
      run_mission:=true model_type:=smolvla checkpoint:=lerobot/smolvla_base \
      device:=cuda vla_timeout_s:=45 ready_timeout_s:=2400 \
      pick_place_seed:=588 use_sim_time:=true gui:=false \
      output_dir:=/tmp/ohh588-out'
```

`ready_timeout_s:=2400` is wall time so SmolVLA can load before the pick.
`vla_timeout_s:=45` is the launch default. This command uses the default nav
budget of 180 simulation seconds. The checked-in logs record the budgets those
runs passed: nav 90, vla 45, ready 2400. Approach-pick finished in 137.2 s,
139.275 s, and 152.43 s of wall time, about 90 simulation seconds, inside that
90 s budget. Launching on the 180 s default covers those legs. The log records
the budget in effect and the torch, LeRobot, and GPU strings published on
`/policy/runtime`.

## Results

Logs: `docs/evidence/ohh-588/run-1.json`, `run-2.json`, and `run-3.json`.
Each run loaded SmolVLA on an NVIDIA GeForce RTX 5060 Ti (torch 2.11.0+cu128,
lerobot 0.4.1). Both Nav2 goals reported status 4 (`succeeded`). The pick
timed out under `cube_in_bin`; the cube and bin poses in every log were
`[0.03756, 1.31544, 0.75]` and `[0.379609, 1.272053, 0.73]`. The return was
skipped, one replan was published for `pick-cube`, and control ended in teleop
with the policy disabled. The dispatcher process exited 1. `ros2 launch`
then returned 0 because that exit shuts the session down.

| Run | Device | Subtasks | Replan | Final mode | Policy enabled | VLA outcome | Timestamp |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 1 | cuda | go-kitchen done; approach-pick done; pick-cube failed; return-bench skipped | pick-cube | teleop | False | timeout | 2026-11-30T06:25:17Z |
| 2 | cuda | go-kitchen done; approach-pick done; pick-cube failed; return-bench skipped | pick-cube | teleop | False | timeout | 2026-11-30T06:31:35Z |
| 3 | cuda | go-kitchen done; approach-pick done; pick-cube failed; return-bench skipped | pick-cube | teleop | False | timeout | 2026-11-30T06:36:33Z |
