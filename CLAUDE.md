# OmniBot agent reference (ROS names & topics)

Canonical names for code, launch files, and docs. **Do not** use legacy `smolvla_node` or arm mux mode `smolvla`.

## ROS nodes (executable = node name unless noted)

| Role | Package | Executable | Node name | Notes |
|------|---------|------------|-----------|--------|
| LeRobot visuomotor inference | `omnibot_lerobot` | `policy_node` | `policy_node` | Multi-backend via `model_type` |
| Pick warning (world model) | `omnibot_lerobot` | `pick_warning_node` | `pick_warning_node` | Publishes `/policy/warning`. Moves nothing |
| OpenVLA base policy | `omnibot_vla` | `vla_node` | `vla_node` | Publishes `/cmd_vel/vla` |
| Arm command mux | `omnibot_rl` | `arm_cmd_mux` | `arm_cmd_mux` | Modes below |
| Base command mux | `omnibot_hybrid` | `cmd_vel_mux` | `cmd_vel_mux` | `/control_mode` gating |
| Autonomy manager | `omnibot_autonomy` | `autonomy_manager` | `autonomy_manager` | Runs a task on base and arm, picks the method. See [docs/autonomy.md](docs/autonomy.md) |
| MoveIt arm gate | `omnibot_rl` | `moveit_arm_gate` | `moveit_arm_gate` | MoveIt → `/arm/joint_commands/moveit` → arm mux |
| BEV stitcher | `omnibot_lerobot` | `bev_stitcher_node` | `bev_stitcher_node` | Required for `policy_node`. The standalone `ros2_bev_stitcher` package names both `bev_stitcher` |

Launch flags: `use_policy` includes `policy_inference.launch.py` (see `hybrid_robot.launch.py`).

## `model_type` vs mux mode

- **`model_type`** (parameter on `policy_node`): LeRobot registry name — `smolvla` (default), `act`, `diffusion`, `openvla`.
- **`/arm/cmd_mode`** (arm mux): `policy` | `rl_arm` — selects `/arm/joint_commands` vs `/arm/joint_commands/rl`.
- **`/control_mode`** (base + arm gate): `teleop` | `xbox` | `nav2` | `vla` | `rl_nav`. Sets both parts. In `xbox` the arm stays in `teleop`.
- **`/base/control_mode`** (base only): the same modes plus `hold`.
- **`/arm/control_mode`** (arm only): `teleop` | `policy` | `rl_arm` | `moveit` | `hold`.

While a client holds control (`/ohho/control/state`), the open mode and mission topics are ignored. See [docs/safety.md](docs/safety.md#one-person-in-control).

## Policy control topics

| Topic | Type | Purpose |
|-------|------|---------|
| `/policy/task` | `std_msgs/String` | Task instruction for `policy_node` |
| `/policy/enable` | `std_msgs/Bool` | Enable inference |

## Topic map (learning / logging)

Mirrored in `omnibot-ai-engines/learning_engine/ros2/topics.py`.

| Topic | Notes |
|-------|--------|
| `/odom` | Base state |
| `/arm/joint_states` | Arm feedback |
| `/camera/front/image_raw` | Front RGB |
| `/camera/wrist/image_raw` | Wrist RGB |
| `/camera/base/bev/image_raw` | Bird's-eye (policy + recorder) |
| `/cmd_vel/out` | Post-mux base command |
| `/arm/joint_commands/out` | Post-mux arm command |
| `/emergency_stop` | `true` latches e-stop. `false` does not release it |
| `/ohho/estop_reset` | Service (`std_srvs/Trigger`). The only release, see [docs/safety.md](docs/safety.md) |

## Arm joint names

SO-101 joints use the `arm_` prefix in commands (see `omnibot_arm` params). Default `arm_driver_node` joint names in some configs omit this prefix — see `omnibot-ai-ros2/omnibot_rl/config/rl_arm_params.yaml`.

## Mechanical constants

Mecanum wheel spacing and limits: `mecanum-kinematics/config/mecanum_params.yaml`, `omnibot_arm` safety (`MAX_JOINT_DELTA_RAD` = 0.15 rad/cycle).

## Test coverage

CPU package line coverage is measured in CI (`scripts/run_cpu_coverage.py`). See [docs/test-coverage.md](docs/test-coverage.md).

## Agent tooling (ECC and Graphify)

This repository includes a project-local ECC Cursor adapter under `.cursor/` and advisory Graphify config. After a fresh clone, install local tools, then build the Graphify prebuilt (required before reading code):

```bash
./scripts/setup-agent-tools.sh
```

Windows:

```powershell
.\scripts\setup-agent-tools.ps1
```

Graphify is REQUIRED, not optional. Before reading code, the prebuilt knowledge graph must exist and be fresh: run the ensure script from the ohho-robotics workspace (`./scripts/graphify-ensure.sh`, Windows `scripts\graphify-ensure.ps1`), or `python <workspace>/scripts/graphify_build.py .` from this repo. If `graphify-out/graph.json` is missing or outdated, BUILD IT FIRST, then ask codebase questions with `graphify query "<question>"`, `graphify path "<A>" "<B>"`, `graphify explain "<concept>"`, or `graphify-out/GRAPH_REPORT.md` before falling back to grep and whole-file reads. Re-run the ensure script after changing code. The ohho-robotics workspace root also keeps a cross-repo graph linking every repository - query it from the workspace root for questions that span repos. Outside the workspace, install the CLI (`uv tool install graphifyy`) and run `graphify update .` (or the `/graphify` skill) to create the prebuilt. Do not silently skip it. The generated `graphify-out/` directory is gitignored.

See [docs/agent-tools.md](docs/agent-tools.md).
