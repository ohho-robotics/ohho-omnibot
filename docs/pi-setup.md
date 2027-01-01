# Set up and test the real robot

For a Raspberry Pi 5 with Ubuntu 24.04 and ROS 2 Jazzy, a Yahboom base, five USB cameras, an Orbbec Astra Pro and an SO-101 arm.

**What has been tested.** The setup script, the build, the Pi launch, 2-D mapping, Nav2 start-up and the tablet gateway were run in an x86 Ubuntu 24.04 container with simulated odometry, IMU and scan data. The operating modes were run there with a simulated Xbox controller and motor board, and the camera feeds and mapping from the tablet with simulated cameras and room. Nothing here has run on a physical robot or on a Pi.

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

This one launch serves every way of driving. You change between them with a button, see [Choose who drives](#5-choose-who-drives). Leave out `nav2:=false` when you want Navigation.

## 4. Connect the tablet

Use either the OhhO console in the tablet's browser or the OhhO Android app. Both connect the same way, straight to the robot over your Wi-Fi. Commands do not pass through the internet or an OhhO server.

```
console or app  --wss, port 8443, pairing code-->  ohho-gateway  -->  rosbridge  -->  ROS topics
                                                   (on the Pi)        (on the Pi)
```

- `ohho-gateway` checks the pairing code and encrypts the link. `rosbridge` turns messages into ROS topics and accepts connections only from the Pi itself.
- The stick goes through `teleop_safety`, which limits the speed and stops the wheels 0.3 s after the tablet goes quiet: Wi-Fi lost, app closed, or browser tab hidden.
- The console page itself is loaded from the internet, so the tablet needs both.

The tablet and the Pi must be on the same Wi-Fi.

1. Get the Pi's address with `hostname -I`.
2. On the tablet open `https://<pi-address>:8443/` and accept the certificate warning. An "unauthorized" page is expected.
3. **Console:** open [OhhO View](https://console.ohho-robotics.com/intelligence/view) and sign in. If the OmniBot is not on your account yet, add it first with **Add Robot** on the [Connect page](https://console.ohho-robotics.com/foundation/connect). In View press **Connect**, choose **Wi-Fi**, and enter `wss://<pi-address>:8443/rosbridge` and the pairing code. Leave the SPKI pin empty, or the browser shows no camera feeds, and tick the certificate box.
   **Android app:** you need version 2.0 or newer. Tap **Pair** (or **More**, then **Settings**). Enter the address, port `8443`, the pairing code, and the certificate pin that the launch prints as `ohho-gateway TLS SPKI pin: sha256/...`. If you can copy the launch's lines to the tablet, **Paste from the robot** fills them in. Tap **Save and connect**.
4. The robot starts stopped. Release the stop (in the app, hold the stop button), tap **Tablet**, then drive slowly.

**Check the direction first.** With the wheels off the ground, push the stick straight forward. All four wheels must turn the same way, forward. If two turn forward and two backward, the robot would go sideways: do not put it on the floor. The Xbox controller sends "forward" on a different axis than the tablet and Nav2, and which one is right for this base has not been checked since the code moved here.

Then check that the stop button works, and that the wheels stop when the tablet's Wi-Fi is turned off.

## 5. Choose who drives

One tap changes the mode. Nothing is restarted.

| Button | `/control_mode` | What drives | It also needs |
|---|---|---|---|
| **Tablet** | `teleop` | The stick on the tablet | |
| **Xbox** | `xbox` | The controller paired with the Pi | A paired controller |
| **Navigation** (**Navigate** in the app) | `nav2` | Nav2 | Nav2 running, a map, and a place to go: see [Navigate](#8-navigate) |
| **AI** | `vla` | A trained model | A model running and a task. The Pi launch does not start one |

- **Console:** the buttons are in the small bar at the top centre of the page, under the robot's name. The bar appears only while a robot is connected, and on every console page except **Connect**. Use the site's menu to change page, because reloading or typing an address can drop the connection.
- **Android app:** they are on the **Drive** screen. The app does not change the mode by itself: if it says "Choose Tablet to drive from here", tap **Tablet**.
- **Terminal:** `ros2 topic pub --once /control_mode std_msgs/msg/String "data: 'xbox'"`

The highlighted button is the mode the robot reports. Everything else is ignored, so a controller that is switched on, or runs flat, cannot block the tablet or Nav2. The robot starts in Navigation mode with nothing to do.

The stop at start-up holds back **Tablet** and **Xbox** only. In **Navigation** and **AI** the robot moves as soon as it gets a goal, so do not send one until the space is clear. After an emergency stop, every mode is held back and changes are refused until you release it. A change is also refused while someone else holds control, for example a Quest headset. An emergency stop puts the robot in Tablet mode. Taking over with **Tablet** or **Xbox** also cancels the current navigation goal, so it does not start again later. Moving the stick in the console switches to Tablet by itself.

### Pair the Xbox controller

Do this once on the Pi. Use Bluetooth: over a USB cable the sticks may be numbered differently, and then the robot does not move.

1. `sudo bluetoothctl`, then `scan on`. If the command is missing, `sudo apt install bluez pi-bluetooth` and restart the Pi.
2. Hold the small button on top of the controller until the logo blinks fast. Note the address shown beside "Xbox Wireless Controller".
3. `pair <address>`, `trust <address>`, `connect <address>`, then `exit`. The logo stays lit.
4. Start the robot launch. Press each trigger once, let go, and run `ros2 topic echo /joy --once`. The fifth and sixth `axes` must be `1.0` and the others about `0`.

If `/joy` stays silent, check that `groups` lists `input`. `setup_pi.sh` adds you to it, and it takes effect at the next login.

### Drive with it

Tap **Xbox** and let go of the controller once. Until then nothing moves, so a held trigger cannot start the robot.

| Control | Action |
|---|---|
| Right trigger / left trigger | Forward / back, more pressure is faster |
| Right stick | Forward, back and turn |
| Left stick, left and right | Turn on the spot |
| D-pad | Forward, back, left, right |
| Start | Hold for turbo |
| A | Beep |

The base stops when the controller is switched off or out of range. The controller has no emergency stop button, so keep the tablet at hand.

`xbox:=false` leaves the controller out of the launch.

## 6. See the cameras

Open [OhhO View](https://console.ohho-robotics.com/intelligence/view) in the tablet's browser, connect as in step 4, and choose the **Cameras** tab. Front and the bird's-eye view (**Base Bev**) start by themselves. Tap Left, Right, Rear, Wrist, Color or Depth to add one. Each feed you add uses more Wi-Fi.

```
five USB cameras --> ROS image topics ------------------+
front, rear, left, right --> bev_stitcher_node --> BEV -+--> web_video_server --> ohho-gateway --> tablet browser
                                                             (MJPEG, on the Pi)   (/video, port 8443,
                                                                                   pairing code)
```

- The feeds go straight from the Pi to the tablet over your Wi-Fi, like the driving commands. They are not recorded or sent to an OhhO server.
- The bird's-eye view is made on the Pi: `bev_stitcher_node` flattens the four base cameras onto the floor and joins them, about 2 m around the robot. It uses the designed camera positions, so the seams may not line up on your robot. The [calibration tool](../ros2-bev-stitcher/docs/CALIBRATION.md) was written for the separate `ros2_bev_stitcher`; its result has not been tried with this launch.
- A note about WebRTC beside a feed is normal. The Pi does not serve WebRTC, so the page uses MJPEG.
- **Depth** travels with the driving commands instead of as video, and is large. Turn it off when you are not looking at it.

**Android app (2.0 or newer):** open **View**, then **Cameras**. Pick one camera, or **All** to see them together, which uses more Wi-Fi. The **Drive** screen also shows a camera. The pictures come through the same secure port 8443. Older versions show "CAMERA OFFLINE" because they ask port 8080, which the robot keeps closed to the network. Do not open that port with `gateway:=false`: that lets anyone on the Wi-Fi drive the robot. Update the app instead.

If a feed stays empty, check the camera on the Pi with `ros2 topic hz /camera/front/image_raw` (or `/camera/base/bev/image_raw`), and its device path in [step 2](#2-check-the-devices).

## 7. Map a room

You can start mapping from the tablet and watch the map grow while you drive.

### Check the scan first

Do this once, with the robot launched as in step 3. Mapping uses a scan made from the depth camera, which faces the *rear* of the robot. Point it at a wall about 3 m away:

```bash
ros2 topic hz /scan
ros2 topic echo /scan --once --field ranges
```

The middle values should be about 3. If they are about 1.2, the camera is tilted down and the scan sees the floor. The robot model tilts the camera 12° **up**, while the comment beside it says **down**, so measure yours. See `depth_camera_joint` in [`omnibot.urdf.xacro`](../omnibot-ros2/omnibot_description/urdf/omnibot.urdf.xacro).

### Start it from the tablet

1. Launch the robot as in step 3, with `slam:=false`.
2. Open [OhhO View](https://console.ohho-robotics.com/intelligence/view) and connect.
3. In **Robot programs**, press **Start** beside **2D mapping**. It changes to *starting*, then *running*.
4. On the **Map** tab the map appears after a few seconds and is redrawn about every 5 seconds. It also shows the robot and what the scan sees now.
5. Drive slowly around the room. The easiest way is the Xbox controller, so you can watch the map at the same time: open the bar at the top, release the stop, then tap **Xbox**. Drive past each wall with the rear of the robot towards it, and finish where you started.
6. Type a name and press **Save map** before you stop. Saved maps are on the [Maps page](https://console.ohho-robotics.com/maps).
7. Press **Stop** beside **2D mapping**. Starting again begins a new, empty map.

**In the Android app:** open **View**, then **Map**, and press **Start** under **2D mapping**. Go to **Drive** to drive, and back to **View** to see the map. The app cannot save a map, so save it in the console before you press **Stop**.

Mapping runs on the robot, so it continues if you close the page or the app.

- *already on* with a grey button, or *always on* in the app: the launch started mapping itself. Use `slam:=false` to control it from the tablet.
- *needs /scan*: the depth camera is not running.
- *No program control from this robot*: the Pi runs older software, or was launched with `programs:=false`.
- If a program fails, its output is in `~/.ros/ohho_programs/slam_2d.log` on the Pi.

The robot cannot load a map that you saved in the console. For navigation it uses the map it is building at that moment.

The base reports the speed it was *told* to go, not measured wheel turns, so wheel slip shows up as map error.

### What each screen shows live

| | Console, OhhO View | Android app 2.0 |
|---|---|---|
| 2-D map | **Map** tab, with the robot and the scan | **View**, **Map**, with the robot and its trail. The scan is not drawn |
| What the depth camera sees in 3-D | **3D cloud** tab, twice a second | **View**, **3D cloud** |
| Cameras and bird's-eye view | **Cameras** tab | **View**, **Cameras** |
| Start and stop mapping | **Robot programs** | **Start** and **Stop** next to the map |

The app receives the 3-D cloud only while **3D cloud** is open.

**3D mapping** in the same list runs RTAB-Map, which is heavy on a Pi and needs the Astra's colour and depth images. No console or app screen shows its finished 3-D map; the 3-D views above show only what the camera sees now.

### Start it on the Pi instead

```bash
ros2 launch omnibot_bringup omnibot_pi.launch.py nav2:=false arm:=false slam3d:=false
```

`slam3d:=false` leaves out RTAB-Map and OctoMap.

## 8. Navigate

The places in [`named_locations.yaml`](../omnibot-ros2/omnibot_hybrid/config/named_locations.yaml) belong to the simulated apartment. **Do not use them, including `home`.**

1. Start the launch with mapping and Nav2: `ros2 launch omnibot_bringup omnibot_pi.launch.py arm:=false slam3d:=false`. A new launch starts a new map, so begin from the same spot each time.
2. Drive to a clear spot and read its position: `ros2 run tf2_ros tf2_echo map base_link`.
3. Add it to `named_locations.yaml` under your own name, then restart the launch from the same starting spot.
4. Send the robot. This selects Navigation mode by itself. Keep a hand on the power switch.

```bash
ros2 topic pub --once /mission/command std_msgs/msg/String "data: 'navigate:<your-place>'"
```

Stop it at any time:

```bash
ros2 topic pub --once /emergency_stop std_msgs/msg/Bool "data: true"
```

## 9. Arm

1. Calibrate it: [`omnibot_arm/CALIBRATION.md`](../omnibot-ros2/omnibot_arm/CALIBRATION.md). Until then every joint angle is wrong.
2. Clear the space around the arm. Launch without `arm:=false`, and with `robot_id:=<id>`.
3. Turn on arm power: `ros2 topic pub --once /arm/enable std_msgs/msg/Bool "data: true"`.
4. Move one joint at a time.

If LeRobot is missing or the arm does not answer, the driver stops with an error. It no longer pretends to move.

Autonomous pick and place runs only in simulation. On the robot it still needs object detection from a real camera or a policy trained on this robot, and then approval: see [autonomy.md](autonomy.md).

## When something fails

Copy the first red `[ERROR]` line, not the last one, and the output of `ros2 node list`. "process has died" names the program that failed; the others keep running.
