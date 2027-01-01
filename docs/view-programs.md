# Programs OhhO View can start

`robot.launch.py` and `omnibot_pi.launch.py` run `program_supervisor.py` (turn it off with `programs:=false`).
It starts and stops the launch files listed in
[`config/programs.yaml`](../omnibot-ros2/omnibot_bringup/config/programs.yaml).

| Topic | Type | Payload |
|---|---|---|
| `/ohho/programs/command` | `std_msgs/String` | `{"id": "slam_2d", "action": "start"}` (or `"stop"`) |
| `/ohho/programs/status` | `std_msgs/String`, latched, 1 Hz | `{"schema": "ohho.programs/v1", "programs": [...]}` |

Each status entry has `id`, `label`, `description`, `state` and `detail`. `state` is
one of `stopped`, `starting`, `running`, `stopping`, `failed`, `external`
(already started some other way) or `unavailable` (a package is not installed).

The topics go through rosbridge, so `ohho-gateway` authenticates them like every
other command. A client can only name a listed id. It cannot pass a package, a
launch file or an argument. None of the listed programs moves the robot.

Output of each program is in `~/.ros/ohho_programs/<id>.log` on the robot.

In simulation, start the supervisor beside the sim:

```bash
ros2 run omnibot_bringup program_supervisor.py --ros-args \
  -p sim:=true \
  -p programs_yaml:=$(ros2 pkg prefix omnibot_bringup)/share/omnibot_bringup/config/programs.yaml
```

## Depth cloud preview

Both launches also run `cloud_preview.py`. It publishes `/ohho/view/points`
(`sensor_msgs/PointCloud2`, xyz only, in `base_footprint`): at most 15000 points,
twice a second. It reads `/camera/depth/points` only while something subscribes
to the preview, so it costs nothing when the View page is not showing the cloud.
Parameters: `input_topic`, `base_frame`, `cloud_frame`, `max_points`, `rate_hz`.

Gazebo names `depth_camera_optical_frame` on the cloud but fills it with
forward-facing axes, so in the simulator set `cloud_frame:=depth_camera_link`.
The default sim also has no depth camera (`minimal_sensors:=true`).
