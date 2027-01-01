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

The mixed mission that reuses this scorer and the same headset Start order is
[docs/sim-mixed-task.md](sim-mixed-task.md).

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

## Live progress, video and a remote model

- Each trial appends `trial_started` and `trial_finished` lines to
  `progress.jsonl` in `output_dir`. The final report is still
  `vla_gazebo_eval.json`, written once all trials end. Only that report is a
  score.
- `record_video:=true` saves `trial-001.mp4` and so on: the wrist camera on
  the left and the top camera on the right, at 5 frames per simulated second.
  A video fault is logged and never changes a score.
- With `model_type:=serve`, set the server's key in the
  `OHHO_SERVE_API_KEY` environment variable. It is not a launch argument, so
  it stays out of the command line.

The OhhO workspace uses all three for **Run in simulation**.

## The 50 test tries

Every arm method is scored on the same 50 tries, so their scores can be
compared. They are in `omnibot_lerobot/config/cube_pick_50.json`: seeds 5000 to
5049, layout `low`, 60 simulated seconds each, with the exact cube and bin
positions. A run that uses all of them records `"try_set": "cube_pick_50"`. If
the scene code no longer produces those positions, the run stops instead of
giving a score.

`scripted_vr_headset` refuses to record low-table demonstrations on these
seeds. Use other seeds, such as 6000 and up, while tuning a method.

Put the model server and the simulator on the same Docker network. Going
through `host.docker.internal` on Windows lost 2 to 3 of every 100 answers, and
a lost answer lowers the score without saying anything about the model.

```bash
docker network create ohho-score
# start `ohho serve` in a container named model-server on that network, then:
docker run --rm --network ohho-score --entrypoint bash \
  -v "$PWD:/repo:ro" -v "$PWD/runs/act:/out" omnibot-sim:local \
  /repo/scripts/demo_path_sim.sh eval 50 5000 \
  model_type:=serve checkpoint:=/path/on/the/server \
  serve_url:=http://model-server:8765 camera_width:=320 camera_rate:=15

python scripts/compare_pick_scores.py ACT=runs/act "Diffusion Policy=runs/dp"
```

The comparison shows each score with its likely range, the tries only one
method solved, and how often luck alone would give that gap. It also shows late
and lost answers. Fifty tries can separate a good method from a poor one, not
two close ones.

Scores on 31 December 2026. Each model was trained once on the same 100
simulated demonstrations, and served from an RTX 5060 Ti. SmolVLA was
fine-tuned for 10,000 steps. The others trained for 24,000.

| Method | Picks | Likely range | Only it / only ACT | By luck | Answer time p50 / p95 (ms) | Late | Lost |
| --- | --- | --- | --- | --- | --- | --- | --- |
| ACT | 21 of 50 | 29% to 56% |  |  | 14 / 45 | 0 | 1 |
| Behaviour cloning | 13 of 50 | 16% to 40% | 9 / 17 | 0.17 | 14 / 41 | 0 | 1 |
| Diffusion Policy | 14 of 50 | 17% to 42% | 8 / 15 | 0.21 | 16 / 101 | 1476 | 1 |
| Flow matching | 29 of 50 | 44% to 71% | 18 / 10 | 0.18 | 19 / 73 | 93 | 1 |
| SmolVLA | 7 of 50 | 7% to 26% | 4 / 18 | below 0.01 | 19 / 284 | 3783 | 14 |

Flow matching has the most picks, but its lead over ACT could be luck. So could
ACT's lead over behaviour cloning and Diffusion Policy. SmolVLA is clearly
behind ACT. Flow matching is also clearly ahead of Diffusion Policy, which uses
the same network: 18 tries only flow matching solved, 3 only Diffusion Policy.

### PPO, scored with exact positions

PPO picked 35 of 50 (likely range 56% to 81%) on 31 December 2026, without any
demonstrations. **This is not a like-for-like comparison with the table above.**
The simulator tells the PPO policy exactly where the cube and the bin are. The
other methods have to work that out from camera pictures.

It was trained by trial and error in MuJoCo, 59 million steps on a CPU, see the
[training guide](../omnibot-ai-engines/rl_engine/README.md#the-arm-pick). In
that simulator it picked 988 of 1,000 new scenes, so it loses a good part of its
skill in Gazebo. All 15 misses ran out of time. In 8 of them `rl_arm_node` had
stopped the arm, because the bin was no longer inside the trained area.

```bash
docker run --rm --entrypoint bash \
  -v "$PWD:/repo:ro" -v "$PWD/runs/ppo:/out" -v "$PWD/runs/arm_ppo:/model:ro" \
  omnibot-sim:local /repo/scripts/demo_path_sim.sh eval 50 5000 \
  model_type:=rl_arm checkpoint:=/model/policy.onnx
```

`sim_pick_poses` supplies the positions and runs in simulation only. On a real
robot nothing publishes `/rl_arm/place_pose` yet, so the policy cannot run there.

Late answers are part of these scores. About 1 in 8 of SmolVLA's answers and 1
in 18 of Diffusion Policy's missed the 100 ms limit. What that cost in picks was
not measured.

- SmolVLA's 14 lost answers were server timeouts in 5 tries, all failures. If
  all 5 had been picks, it would have 12 of 50.
- One SmolVLA pick (seed 5048) was counted at the 60 second limit, with the cube
  inside the bin but about 4 cm above where it normally rests.
- Two ACT tries (seeds 5041 and 5047) ended as `pose_unread` and count as
  failures. The position reader now tries again when it crashes. Flow matching
  and SmolVLA were scored with that fix, the first three methods without it.

### Warning of a failing pick

`warning_model:=/model/warning.onnx` runs a world model next to a camera policy.
It warns of picks that are about to fail and does not change the score. On 60
unseen flow matching tries it warned within 25 seconds of all 29 failures, with
2 false alarms in 30 good picks. One try was left out because the policy server
failed. `record_tries:=/out/tries` records the tries it learns from. See the
[world_engine guide](../omnibot-ai-engines/world_engine/README.md).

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
the error text. Do not change the scorer or the guard. The adapter calls
`predict_action` with `unnorm_key` `bridge_orig` and `do_sample` false,
the dataset key on that checkpoint's model card. Without a key the model
raises and the driver counts inference errors instead of an action.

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

These rows are the GPU runs in Gazebo Harmonic, world `apartment`, seeds
446 through 455, task "pick up the cube and place it in the bin". Both
checkpoints are the public base weights, used zero-shot.
`claims_task_success` is false on both logs.

| Model | Checkpoint | Device | Trials | Successes | Success rate | Latency mean / p50 / p95 (ms) | Guard trips | Status |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| smolvla | lerobot/smolvla_base | cuda (NVIDIA GeForce RTX 5060 Ti) | 10 | 0 | 0.000 | 17.203 / 3.15 / 8.054 | 33 | ran |
| openvla | openvla/openvla-7b | cuda (NVIDIA GeForce RTX 5060 Ti) | 10 | 0 | 0.000 | 348.201 / 333.797 / 451.767 | 768 | ran |

SmolVLA loaded on CUDA. The mux forwarded 899 of 900 policy arm commands.
33 of 933 inferences were later than the unchanged 100 ms stale limit.
The cube never entered the bin: 0 of 10. `guard_active` is true and the
largest observed joint step was 0.15 rad.

OpenVLA loaded in 4-bit on the same RTX 5060 Ti. All 768 inferences
finished without an error, and every one was slower than that 100 ms
limit (p50 333.797 ms), so PolicyGuard dropped each tick and forwarded no
arm command. `max_observed_joint_delta_rad` is null because no command was
published. The cube never entered the bin: 0 of 10. The joint-delta limit
stayed 0.15 rad. Both runs returned control to teleop and disabled
inference. The guard, the muxes, and the cube-in-bin scorer were not
changed to produce these numbers.
