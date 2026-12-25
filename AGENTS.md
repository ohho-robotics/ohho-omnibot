## Cursor Cloud specific instructions

This repository is a meta-workspace (ROS 2 robot, AI engines, Android). The Quest app is OhhO-VR (private Quest app repo); `omnibot-vr/` in this repo is only a retirement pointer. On a headless Linux VM without a robot, GPU, or the Android SDK, develop the pure-Python cores below. Standard install and test commands are in each package README (`mecanum-kinematics/README.md`, `omnibot-ai-engines/learning_engine/README.md`, `omnibot-ai-engines/agent_engine/ARCHITECTURE.md`, `yahboom-python-driver/README.md`, `ros2-bev-stitcher/README.md`).

ROS node and mux naming (`policy_node`, arm mode `policy` | `rl_arm`, LeRobot `model_type` `smolvla`, and topics) lives in [CLAUDE.md](CLAUDE.md). CPU test line coverage is described in [docs/test-coverage.md](docs/test-coverage.md); reproduce with `python scripts/run_cpu_coverage.py` in `.venv`.

- Use the repo-local virtualenv at `.venv` (`source .venv/bin/activate`). It is not committed. Editable installs: `mecanum-kinematics`, `omnibot-ai-engines/learning_engine`, `omnibot-ai-engines/agent_engine`, `yahboom-python-driver`. Dev extras in that env: `pytest`, `numpy`, `pyserial`, `pyyaml`.
- Tests that pass with only that env:
  - `pytest mecanum-kinematics/tests`
  - `pytest yahboom-python-driver/tests`
  - `pytest ros2-bev-stitcher/tests` (the test file puts the package on `sys.path`; numpy is enough)
  - `python3 -m unittest discover -s omnibot-ai-engines/learning_engine/tests -t omnibot-ai-engines`
  - `python3 -m unittest discover -s omnibot-ai-engines/agent_engine/tests -t omnibot-ai-engines`
  - `PYTHONPATH=omnibot-ai-engines pytest omnibot-ai-engines/data_engine/tests` (the synchronizer test is numpy-only; do not `pip install -e` `data_engine`, its `setup.py` pulls torch)
- There is no project linter config (no ruff, flake8, or pre-commit). `python3 -m compileall` on the Python trees is the syntax check.
- `omnibot-ros2/omnibot_arm/test` imports `rclpy` at module load, and `omnibot_hybrid` / `omnibot_driver` tests import ROS message packages. ROS 2 Jazzy is not installed. The root README's `colcon` / `ros2 launch` flow needs Ubuntu 24.04 + ROS 2 Jazzy and, for simulation, Gazebo. `omnibot-digital-twin/docker/docker-compose.yml` still points at a missing `digital_twin/docker/Dockerfile.sim` and `robot_ws/install/setup.bash`.
- `omnibot-android` needs the Android SDK and JDK 17 (`./gradlew`). Quest work belongs in OhhO-VR (private Quest app repo). `vla_engine`, `lerobot_engine`, and `rl_engine` need GPU stacks (torch / Isaac) and are not installed.
- `omnibot-android` needs the Android SDK and JDK 17 (`./gradlew`). `omnibot-vr` is a Unity project (`ProjectSettings/ProjectVersion.txt`). `vla_engine` is packaged via `omnibot-ai-engines/vla_engine/pyproject.toml`; CI installs CPU torch and runs `pytest omnibot-ai-engines/vla_engine/tests`. Full OpenVLA inference still needs a GPU stack (`torch`, `transformers`). `lerobot_engine` and `rl_engine` need GPU stacks (torch / Isaac) and are not installed by default.

## Boundary with closed OhhO OS (since 21 Nov 2026)

This repository stays Apache-2.0 and public. OhhO OS after the `last-apache-2.0` tag, OhhO Planning, OhhO Fleet and OhhO Verified are proprietary. Never copy, vendor or bundle their code, binaries or models here. Talk to OhhO OS only through public interfaces (documented ROS 2 topics/services/actions, and the `ohho` CLI/API of `ohho-os` 1.1.2, Apache-2.0). Outside contributions need a DCO sign-off (`git commit -s`); see CONTRIBUTING.md.

## Agent tooling (ECC and Graphify)

This repository includes a project-local ECC Cursor adapter under `.cursor/` and advisory Graphify config. After a fresh clone, install local tools and optionally build the knowledge graph:

```bash
./scripts/setup-agent-tools.sh
```

Windows:

```powershell
.\scripts\setup-agent-tools.ps1
```

Graphify is optional. If the `graphify` CLI is on your PATH and `graphify-out/graph.json` exists, you may use `graphify query`, `graphify path`, or `graphify explain` for codebase questions. If Graphify is not installed, use the normal repo tools. Do not fail a task because Graphify is missing. The generated `graphify-out/` directory is gitignored.

See [docs/agent-tools.md](docs/agent-tools.md).

## Start from the latest main
Do this before reading code, planning or editing in any git repository:
1. Run `git fetch --prune origin`. Report the current branch and how many commits it is behind and ahead of the default branch (`origin/main` unless the remote says otherwise).
2. Start new work on a fresh branch or worktree cut from `origin/main`. Never build on an old branch or one whose pull request is already merged. To continue unfinished work that is behind, bring it up to date first.
3. Never discard or overwrite uncommitted or unpushed work to get up to date. If it is in the way, use a separate worktree or ask.
4. In a folder holding several repositories, do this for each repository you touch.
5. If the fetch fails, say so and stop before building.
