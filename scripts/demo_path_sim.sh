#!/usr/bin/env bash
# Copyright 2026 OhhO Robotics
# SPDX-License-Identifier: Apache-2.0
# Build the workspace in a throwaway copy, then record the path demo or run
# the scripted pick. Sim only. Pass "pick [episodes] [seed] [launch args]" for
# the pick, e.g. "pick 20 1000 camera_width:=320 camera_rate:=15", or
# "eval [trials] [seed] [launch args]" to score a policy on the same scene, e.g.
# "eval 20 5000 model_type:=serve serve_url:=http://host.docker.internal:8000".
#
#   docker run --rm --entrypoint bash \
#     -v "$PWD":/repo:ro -v "$PWD/demo-out":/out omnibot-sim:test \
#     /repo/scripts/demo_path_sim.sh
set -eo pipefail

mkdir -p /tmp/ws
cd /repo
tar --exclude=./.git --exclude=./demo-out --exclude=./graphify-out \
  --exclude=./omnibot-vr --exclude=./omnibot-android -cf - . | tar -xf - -C /tmp/ws
cd /tmp/ws
# A Windows checkout has CRLF endings and stores symlinks as text files.
grep -rIl $'\r' . | xargs -r sed -i 's/\r$//'
for link in src/*; do
  if [[ -f "$link" && ! -L "$link" ]]; then
    target=$(cat "$link"); rm "$link"; ln -s "$target" "$link"
  fi
done

source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --base-paths src \
  --packages-up-to omnibot_lerobot omnibot_bringup omnibot_navigation omnibot_hybrid omnibot_rl \
  > /out/colcon.log 2>&1 || { tail -30 /out/colcon.log; exit 1; }
source install/setup.bash

export ROS_DOMAIN_ID=158 ROS_LOCALHOST_ONLY=1
unset CYCLONEDDS_URI OHHO_ARM_HARDWARE
# CPU rendering. Docker Desktop on WSL2 offers no NVIDIA OpenGL.
export LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe MESA_GL_VERSION_OVERRIDE=3.3
export QT_QPA_PLATFORM=offscreen
export OMNIBOT_AI_ENGINES=$PWD/omnibot-ai-engines
export PYTHONPATH="$OMNIBOT_AI_ENGINES:${PYTHONPATH:-}"

source vendor/ohho_ports/ports.env
# WATCH=1 serves the cameras over HTTP (publish OHHO_PORT_WEB_VIDEO_SERVER).
# Call it after ROS_DOMAIN_ID is set, or it lists no cameras.
watch_cameras() {
  if [[ -n "${WATCH:-}" ]]; then
    ros2 run web_video_server web_video_server --ros-args -p port:="$OHHO_PORT_WEB_VIDEO_SERVER" \
      > /out/video-server.log 2>&1 &
  fi
}

if [[ "${1:-path}" == "pick" ]]; then
  export ROS_DOMAIN_ID=159
  watch_cameras
  rm -rf /out/pick-dataset
  timeout "${PICK_TIMEOUT:-3600}" ros2 launch omnibot_lerobot scripted_vr_pick.launch.py \
    pick_place_layout:=low episodes:="${2:-1}" pick_place_seed:="${3:-237}" \
    output_dir:=/out/pick-dataset "${@:4}" > /out/pick.log 2>&1 || true
  grep -hE 'PICK_RESULT|SCRIPTED_VR_PICK|episode|scripted_vr_headset' /out/pick.log | tail -20
  exit 0
fi

if [[ "${1:-path}" == "eval" ]]; then
  export ROS_DOMAIN_ID=160
  watch_cameras
  timeout "${EVAL_TIMEOUT:-28000}" ros2 launch omnibot_lerobot vla_gazebo_eval.launch.py \
    layout:=low run_eval:=true trials:="${2:-10}" seed_start:="${3:-5000}" \
    trial_timeout_s:=60.0 output_dir:=/out "${@:4}" > /out/eval.log 2>&1 || true
  cat /out/vla_gazebo_eval.md
  exit 0
fi

watch_cameras
python3 scripts/record_path_demo.py --out /out/path-demo.mp4 --timeout 3500 > /out/recorder.log 2>&1 &
recorder=$!
timeout 3600 ros2 launch omnibot_lerobot sim_mixed_task.launch.py \
  run_mission:=true model_type:=reference_linear checkpoint:=reference_linear device:=cpu \
  graph_path:="$PWD/omnibot-ai-ros2/omnibot_lerobot/config/path_demo_kitchen_table_desk.json" \
  nav_timeout_s:=300.0 ready_timeout_s:=900.0 output_dir:=/out > /out/launch.log 2>&1 || true
wait $recorder || true
cat /out/recorder.log
grep -h MISSION /out/launch.log | tail -12
