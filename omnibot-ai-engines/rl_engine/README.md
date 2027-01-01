# rl_engine

Reinforcement learning for OmniBot, with ONNX export for the robot:

- **nav**: base navigation in Isaac Lab (27 values in, 3 velocity deltas out)
- **arm pick**: `mujoco_arm`, trained in MuJoCo on the CPU (50 values in, 6 joint
  steps out). See [the arm pick](#the-arm-pick)

The older Isaac Lab arm scripts (`train_arm.py`, `omnibot_arm_env.py`) were never
run to a result. `rl_arm_node` does not accept their 30-value policies.

The exported `.onnx` files are loaded by the ROS nodes in
`robot_ws/src/omnibot_rl/` (`rl_nav_node`, `rl_arm_node`).

> The Isaac Lab parts need Isaac Sim and Isaac Lab on a GPU PC. This is **not** part of the
> `colcon` workspace build — run it standalone.

## Layout

```
rl_engine/
├── mujoco_arm/             # the arm pick: scene, reward, PPO, training
├── scripts/
│   ├── train_nav.py        # PPO training for the base nav policy
│   └── train_arm.py        # PPO training for the arm policy
├── envs/
│   ├── omnibot_nav_env.py  # Mecanum base RL env
│   └── omnibot_arm_env.py  # SO-101 arm RL env
├── tasks/mdp/              # actions, observations, rewards, terminations
├── export/export_policy.py # checkpoint (.pt) → ONNX / TorchScript
├── config/                 # nav_train.yaml, arm_train.yaml,
│                           # domain_randomization.yaml, wandb_sweep_{nav,arm}.yaml
└── requirements.txt        # isaaclab>=1.1.0, torch>=2.1, onnxruntime-gpu>=1.16
```

## The arm pick

PPO learns to put a 4 cm cube in a bin from a reward alone: no demonstrations
and no planned path. It runs on a normal CPU, no GPU or Isaac needed.

```bash
pip install mujoco torch onnx onnxruntime numpy
export PYTHONPATH=omnibot-ai-engines:omnibot-ai-ros2/omnibot_rl
python -m rl_engine.mujoco_arm.train --out runs/arm_ppo --updates 900
python -m rl_engine.mujoco_arm.train --out runs/arm_ppo --check 1000
```

Training goes on from `resume.pt` when it is started again. `policy.onnx` is the
file for `rl_arm_node`. Score it in Gazebo with `model_type:=rl_arm`, see
[docs/vla-gazebo-eval.md](../../docs/vla-gazebo-eval.md#the-50-test-tries).

- `scene.py` copies the low pick scene of Gazebo. `env.py` copies the arm's
  trajectory controller as well. Without that, a policy that picked 98% here
  picked nothing in Gazebo.
- The policy sees joint positions, the cube pose and the bin position. It sees
  no camera, so something else has to find the cube.
- Arm speed, delay, finger grip, cube weight and size vary between copies.

## Setup

```bash
# Install Isaac Lab first (see requirements.txt header), then:
pip install -r rl_engine/requirements.txt
```

## Key design decisions

- Actions are velocity/position **deltas**, matching the Yahboom driver's
  0.05 m/s ramp limiter and the arm's ±0.05 rad/step clamp.
- `MecanumWheelActionTerm` uses the exact OmniBot constants
  (`lx=0.0825`, `ly=0.1075`, `r=0.04`).
- `ActionDelayTerm` (1–3 steps at 20 Hz = 50–150 ms) models servo bus latency.
- Domain randomization (`config/domain_randomization.yaml`) is disabled by
  default; enable it only during training.

## Train → Export workflow

```bash
# 1. Train (nav example)
python rl_engine/scripts/train_nav.py --num_envs 512 --max_iterations 2000 \
    --log_dir ~/logs/omnibot_nav

# 2. Export to ONNX
python rl_engine/export/export_policy.py \
    --checkpoint ~/logs/omnibot_nav/checkpoints/model_2000.pt \
    --output ~/models/omnibot_nav_policy.onnx --type nav

# 3. Copy the .onnx to the robot and launch RL inference
#    ros2 launch omnibot_hybrid hybrid_robot.launch.py use_rl:=true
```

Common flags — train: `--num_envs`, `--max_iterations`, `--log_dir`, `--resume`,
`--seed`. Export: `--checkpoint`, `--output`, `--type {nav,arm}`, `--both`
(ONNX + TorchScript), `--wandb_project`, `--wandb_source_run`.

## W&B

`train_nav.py`/`train_arm.py` accept `--wandb_project`; Bayesian sweeps live in
`config/wandb_sweep_nav.yaml` and `config/wandb_sweep_arm.yaml`.

## See also

- `robot_ws/src/omnibot_rl/` — on-robot ONNX inference nodes + config
- `learning_engine/` — the `online_rl` trainer delegates to this engine
