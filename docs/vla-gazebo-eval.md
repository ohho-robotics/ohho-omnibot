# VLA policies in Gazebo (OHH-446)

Run SmolVLA or OpenVLA through `policy_node` in the headless Gazebo apartment
pick scene, then score whether the cube ends inside the bin. The policy stays
off until the eval driver publishes the same Start sequence as the headset.
`SafetyGate`, `teleop_safety`, `PolicyGuard`, `arm_cmd_mux`, and e-stop are
unchanged.

This is simulation only. The launch includes `sim.launch.py` and refuses to
start unless `use_sim_time` is true, `gui` is false, `ROS_LOCALHOST_ONLY=1`,
and `ROS_DOMAIN_ID` is an integer from 0 to 232 other than 30. It does not
start a hardware bringup and it does not set `OHHO_ARM_HARDWARE`.

## What success means

A trial succeeds only when the cube centre is inside the bin at the end of
the time limit. The predicate is `cube_in_bin` in
`scripts/eval_pick_place.py` (4 cm cube, 8 mm bin walls). A timeout, a missed
pose, or a cube that never enters the bin is not success. Zero-shot base
checkpoints are expected to score 0 on this robot. That rate is a measurement,
not a tuning target.

`reference_linear` and `reference_mlp` are tiny CPU models with random numpy
weights. A log from those models is a plumbing check. `claims_task_success`
stays false even if the cube happens to end in the bin.

## Safety

- Gazebo only (`world:=apartment`, `pick_place:=true`, `gui:=false`, `vr:=true`).
- `teleop_safety`, `cmd_vel_mux`, and `arm_cmd_mux` start in teleop.
- `policy_node` does not enable itself. The driver publishes, in headset
  order, `/policy/task`, `/policy/enable` true, `/arm/cmd_mode` `policy`,
  and `/control_mode` `vla`.
- When the trials finish, the driver publishes `/control_mode` `teleop` and
  `/policy/enable` false.
- Black frames are refused, late ticks are dropped, and joint targets stay
  inside 0.15 rad per cycle. The launch aborts if the node reports a
  different joint-delta limit.
- The default `run_eval:=false` starts the scene and the policy node and
  does not switch modes.

## GPU machine

Use a ROS 2 Jazzy + Gazebo Harmonic image, `--gpus all`, and a unique
container name. Keep `ROS_LOCALHOST_ONLY=1` and a domain id other than 30.
`omnibot-sim:test` on this project is that sim image. Install a CUDA torch
build that supports the GPU, then LeRobot, into the same interpreter that
imports `rclpy`. Do not upload weights.

```bash
export ROS_LOCALHOST_ONLY=1
export ROS_DOMAIN_ID=146
unset OHHO_ARM_HARDWARE
export OMNIBOT_AI_ENGINES="$PWD/omnibot-ai-engines"
export PYTHONPATH="$OMNIBOT_AI_ENGINES${PYTHONPATH:+:$PYTHONPATH}"

ros2 launch omnibot_lerobot vla_gazebo_eval.launch.py \
  run_eval:=true \
  model_type:=smolvla \
  checkpoint:=lerobot/smolvla_base \
  device:=cuda \
  trials:=10 \
  seed_start:=446 \
  trial_timeout_s:=45 \
  ready_timeout_s:=2400 \
  task:="pick up the cube and place it in the bin" \
  output_dir:=/tmp/ohh446-smolvla
```

OpenVLA is the same launch with `model_type:=openvla`,
`checkpoint:=openvla/openvla-7b`, and `openvla_4bit:=true` so a 16 GB GPU
can hold the weights. If 4-bit cannot load, run once with
`openvla_4bit:=false` (bf16). If that also fails, keep the not-run log and
the error text. Do not change the scorer or the guard.

Without `run_eval:=true` the scene stays in teleop. A second terminal can
run `ros2 run omnibot_lerobot vla_gazebo_eval` with the same domain and
`sim_session:=true`.

Logs are `vla_gazebo_eval.json` and `vla_gazebo_eval.md` in `output_dir`.
The schema is `omnibot_lerobot/schemas/vla_gazebo_eval.v1.json`. A run that
does not happen is `run_status: not_run` and the notes start with `not run`.
Success counts and latency stay null in that case.

## CPU CI

`.github/workflows/vla-sim.yml` uses `ros:jazzy-ros-base-noble` and llvmpipe,
same shape as the sim-smoke job. It runs the pure-Python tests, then one
headless trial:

```bash
export OMNIBOT_VLA_SIM=1
export ROS_LOCALHOST_ONLY=1
export ROS_DOMAIN_ID=146
export LIBGL_ALWAYS_SOFTWARE=1
export GALLIUM_DRIVER=llvmpipe
export QT_QPA_PLATFORM=offscreen
export MESA_GL_VERSION_OVERRIDE=3.3

python3 -m pytest omnibot-ai-ros2/omnibot_lerobot/test/test_vla_gazebo_eval.py -q
ros2 launch omnibot_lerobot vla_gazebo_eval.launch.py \
  run_eval:=true plumbing:=true \
  model_type:=reference_linear checkpoint:=reference_linear device:=cpu \
  trials:=1 seed_start:=446 trial_timeout_s:=8 ready_timeout_s:=240 \
  use_sim_time:=true gui:=false
```

`reference_linear` does not download a checkpoint. The plumbing test checks
camera frames, policy commands through `arm_cmd_mux`, the 0.15 rad guard,
the return to teleop, and a schema-valid log. It does not treat that log as
task success.

## Results

Generated from `docs/evidence/ohh-446/`. Latency is mean / p50 / p95
milliseconds from `policy_node` `/policy/inference_ms`. A `not_run` row
means that model was not scored. The JSON notes contain the reason, and
success counts stay empty.
