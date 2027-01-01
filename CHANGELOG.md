# Changelog

All notable changes to the OmniBot VR profile are documented here.

## [Unreleased]

### Added

- `omnibot_pi.launch.py` runs the OhhO View program supervisor and depth cloud preview, so mapping can be started and watched from the tablet. [docs/pi-setup.md](docs/pi-setup.md) covers the camera feeds, the bird's-eye view and live mapping. Tested in a container with simulated sensors.
- Leader arm teleop through `teleop_safety` and `arm_cmd_mux` (`leader_follow:=true`). Off by default, and starts only once both arms match. Not tested on hardware. See [docs/leader-teleop.md](docs/leader-teleop.md).
- OHH-446: sim-only Gazebo eval for SmolVLA and OpenVLA through `policy_node` (`vla_gazebo_eval.launch.py`, `vla_gazebo_eval`). Logs and the run instructions are in [docs/vla-gazebo-eval.md](docs/vla-gazebo-eval.md). The joint-delta guard, muxes, and e-stop are unchanged. This entry is not part of the VR profile tag below.
- OHH-588: sim-only mixed task in Gazebo. One graph navigates to the kitchen, drives to the pick table, runs the VLA pick through the existing mux and `cube_in_bin` scorer, then returns to the desk waypoint. Per-subtask events go to `/ohho/mission/events`. A failure publishes `/ohho/mission/replan` and skips dependents. See [docs/sim-mixed-task.md](docs/sim-mixed-task.md).

### Fixed

- `arm_driver_node` works with LeRobot 0.3.3. A missing library or a failed bus connection is now an error instead of a silent switch to simulation. Set `simulate:=true` to run without an arm. Tested with a fake bus, not on hardware.
- An arm command that leaves out a joint now holds that joint. It used to move towards 0. The Gazebo arm follows the same rule.
- A failed servo read no longer publishes zeros as the arm's position.
- `robot_with_joy.launch.py` and `bringup_with_xbox.launch.py` drive again. They started the ros2_control base, which does not read `/joy`.
- The Pi launch starts from a fresh clone. The motor and arm driver scripts were not executable, so a `--symlink-install` build could not launch them.
- 2-D mapping works from the Pi launch. slam_toolbox was never activated, and the EKF attached `odom` to `base_link` instead of the URDF root `base_footprint`. Checked in a container with simulated sensors, not on hardware.
- Documented launch commands use the file name only. The old form with a `master/` folder in front does not work.

### Added for the physical robot

- Mode `xbox` on `/control_mode`. The Xbox controller goes through `cmd_vel_mux` on the Pi launch, so the tablet, Nav2 and the controller can be switched without a restart, and an idle controller no longer blocks the others. Checked in a container with a simulated controller and motor board, not on hardware.
- A person who selects `teleop` or `xbox` ends the running mission and its Nav2 goal.
- `scripts/setup_pi.sh`, `scripts/robot_env.sh` and [docs/pi-setup.md](docs/pi-setup.md). The setup patches the Astra driver so it builds on Jazzy.
- `base_port`, `arm_port` and `slam3d` arguments on `omnibot_pi.launch.py`.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/).

**Status:** not yet tagged. This is not an OmniBot `v1.0.0` release of the whole repository, and it is not a GitHub Release.

## [vr-profile 1.0.0] — not released yet

Intended git tag: `vr-profile-v1.0.0`.

Baseline of this paperwork branch: `origin/main` at `d296c9be6cc898e11e8f671c2457292b30cec905` (merge of PR #29). That commit has no `sim_vr.launch.py`, no `robot_vr.launch.py`, and no `docker-compose.gpu.yml`. No git tags exist in this repository.

The image name pinned by the coordinated notes is a placeholder: `ghcr.io/ohho-robotics/omnibot-sim:vr-1.0.0`. It is not published. Commands a human would run later are in [docs/releases/vr-profile-tag-commands.md](docs/releases/vr-profile-tag-commands.md).

### Added

Prepared on branch tips. Not merged to `origin/main`. Not tagged.

- **Sim VR profile** — `omnibot_bringup` `sim_vr.launch.py` includes `sim.launch.py` with `world:=apartment` and `vr:=true`. Branch `ohh-198-sim-vr-profile`, tip `fd1dcdcc227d08589f28c61bfc2cbc58a6ce8d32`. `ohh-220-real-vr-profile` contains this file.
- **Real-robot VR profile** — `robot_vr.launch.py` and shared `vr_topic_contract.yaml`, loaded by both the sim and real launches. Branch `ohh-220-real-vr-profile`, tip `b010b84c2bab7ec4f11f928af1b20be1fc31cc95`. That tip contains `sim_vr.launch.py` and `robot_vr.launch.py`. It does not contain `docker-compose.gpu.yml`. The systemd unit in that branch is not enabled by the repo.
- **GPU compose service** — `docker-compose.gpu.yml` service `sim-vr` runs `sim_vr.launch.py` (`world:=apartment`, `vr:=true`, `gui:=false`) and sets `image: ghcr.io/ohho-robotics/omnibot-sim:latest`. The comment in that file says CI does not push the image, and names `ghcr.io/ohho-robotics/omnibot-sim:vr-<sha>` as the manual form. Branch `ohh-204-sim-gpu-container`, tip `ddb4beefd3e81f9c6ae0d21f75a9b0820023de05`. That tip has `sim_vr.launch.py` and the compose file. It does not have `robot_vr.launch.py`. It is not a descendant of the `ohh-220` tip.
- **Descriptor publisher** — branch `ohh-214-robot-descriptor`, tip `764e10a49c43d8c3a290a6f70a8c35d1c3179216`, publishes a `RobotDescriptor`. That tip is not the VR profile tag by itself.

### Not in this tag's tree

- The duplicate Quest Unity project still listed as `omnibot-vr/` in the `origin/main` README is retired on branch `ohh-192-retire-omnibot-vr` (`2071fa9`). The headset client for the coordinated set is OhhO-VR, which is also not yet tagged.
- WebRTC on the robot (`ohh-210-webrtc-streamer`, tip `6056516`) is not the sim profile tag.
- No commit today has `sim_vr.launch.py`, `robot_vr.launch.py`, and `docker-compose.gpu.yml` together. Do not tag `origin/main`.

### Known limits

- `vr-1.0.0` is a placeholder image tag. The compose file that exists on `ohh-204` still says `:latest`.
- This changelog does not claim a hardware run, a Quest sideload, or a GHCR publish.
