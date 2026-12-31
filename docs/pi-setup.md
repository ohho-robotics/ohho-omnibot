# Set up and test the real robot

For a Raspberry Pi 5 with Ubuntu 24.04 and ROS 2 Jazzy, a Yahboom base, five USB cameras, an Orbbec Astra Pro and an SO-101 arm.

**What has been tested.** The setup script, the build, the Pi launch, 2-D mapping, Nav2 start-up and the tablet gateway were run in an x86 Ubuntu 24.04 container with simulated odometry, IMU and scan data. Nothing here has run on a physical robot or on a Pi.

## 1. Install

```bash
cd ~/ohho-omnibot
./scripts/setup_pi.sh --arm
```

Leave out `--arm` if you are not testing the arm; it downloads about 2 GB. The script also builds the Astra driver, which needs a patch on Jazzy, in `~/astra_ws`. If the Pi runs out of memory, run it again with `WORKERS=1`.

Log out and in again. Then run this in **every** terminal:

```bash
source ~/ohho-omnibot/scripts/robot_env.sh
```

## 2. Check the devices

```bash
ls -l /dev/serial/by-id/ /dev/v4l/by-path/
```

The launch expects the base on `/dev/ttyUSB0` and the arm on `/dev/ttyACM0`. Pass `base_port:=`, `arm_port:=`, `cam_front:=`, `cam_rear:=`, `cam_left:=`, `cam_right:=` or `cam_wrist:=` if yours differ.

To check the arm's six servos on their own, use OhhO OS. After `setup_pi.sh --arm`, install it once into the same environment:

```bash
cd ~/ohho-os && git fetch origin && git switch fix/feetech-lerobot-033
pip install -e ".[serial]"
```

Then, with the ROS launch stopped, because only one program can use a serial port:

```bash
ohho selftest --robot omnibot --transport feetech:///dev/ttyACM0
```

Support the arm first. The check does not move it, but it switches the servos' torque off when it ends. Look at the `sts3215_servos` line; `imu_rate` fails here because this command does not open the base.

## 3. Start

Put the robot on blocks with the wheels off the ground. Keep the battery switch within reach.

```bash
export OHHO_GATEWAY_TOKEN=$(openssl rand -hex 16); echo "$OHHO_GATEWAY_TOKEN"
ros2 launch omnibot_bringup omnibot_pi.launch.py slam:=false nav2:=false arm:=false
```

The printed code is the pairing code. `ros2 launch` takes the file name only; `master/omnibot_pi.launch.py` is not found.

## 4. Connect the tablet

The tablet and the Pi must be on the same Wi-Fi.

1. Get the Pi's address with `hostname -I`.
2. On the tablet open `https://<pi-address>:8443/` and accept the certificate warning. An "unauthorized" page is expected.
3. In the console open **Connect**, choose **Wi-Fi**, and enter `wss://<pi-address>:8443/rosbridge` and the pairing code. Leave the SPKI pin empty and tick the certificate box.
4. The robot starts stopped. Release the stop, then drive slowly.

Before it goes on the floor, check that every direction is right, that the stop button works, and that the wheels stop when the tablet's Wi-Fi is turned off.

## 5. Map a room

Stop the launch and start it again with mapping:

```bash
ros2 launch omnibot_bringup omnibot_pi.launch.py nav2:=false arm:=false slam3d:=false
```

`slam3d:=false` leaves out RTAB-Map and OctoMap, which are heavy on a Pi.

**Check the scan first.** The depth camera faces the *rear* of the robot. Point it at a wall about 3 m away:

```bash
ros2 topic hz /scan
ros2 topic echo /scan --once --field ranges
```

The middle values should be about 3. If they are about 1.2, the camera is tilted down and the scan sees the floor. The robot model tilts the camera 12° **up**, while the comment beside it says **down**, so measure yours. See `depth_camera_joint` in [`omnibot.urdf.xacro`](../omnibot-ros2/omnibot_description/urdf/omnibot.urdf.xacro).

Then drive slowly. The base reports the speed it was *told* to go, not measured wheel turns, so wheel slip shows up as map error.

## 6. Navigate

The places in [`named_locations.yaml`](../omnibot-ros2/omnibot_hybrid/config/named_locations.yaml) belong to the simulated apartment. **Do not use them, including `home`.**

1. Launch as in step 5 without `nav2:=false`. A new launch starts a new map, so begin from the same spot each time.
2. Drive to a clear spot and read its position: `ros2 run tf2_ros tf2_echo map base_link`.
3. Add it to `named_locations.yaml` under your own name, then restart the launch from the same starting spot.
4. Send the robot. Keep a hand on the power switch.

```bash
ros2 topic pub --once /mission/command std_msgs/msg/String "data: 'navigate:<your-place>'"
```

Stop it at any time:

```bash
ros2 topic pub --once /emergency_stop std_msgs/msg/Bool "data: true"
```

## 7. Arm

1. Calibrate it: [`omnibot_arm/CALIBRATION.md`](../omnibot-ros2/omnibot_arm/CALIBRATION.md). Until then every joint angle is wrong.
2. Clear the space around the arm. Launch without `arm:=false`, and with `robot_id:=<id>`.
3. Turn on arm power: `ros2 topic pub --once /arm/enable std_msgs/msg/Bool "data: true"`.
4. Move one joint at a time.

If LeRobot is missing or the arm does not answer, the driver stops with an error. It no longer pretends to move.

Autonomous pick and place runs only in simulation. On the robot it still needs object detection from a real camera or a policy trained on this robot, and then approval: see [autonomy.md](autonomy.md).

## When something fails

Copy the first red `[ERROR]` line, not the last one, and the output of `ros2 node list`. "process has died" names the program that failed; the others keep running.
