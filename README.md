# DexHand Teleoperation

Real-time vision-based teleoperation of a simulated 3D-printed dexterous
robotic hand (DexHand). A single webcam tracks hand landmarks via MediaPipe,
retargets finger joint angles onto the DexHand URDF, and publishes them over
ROS2 to drive a live mirror of the hand in RViz2. No hardware yet — hardware
integration is planned for a later phase.

## Tech Stack

- Python 3.10, isolated in a venv to avoid conflicts with system ROS2 packages
- MediaPipe Tasks API (`HandLandmarker`) — not the deprecated `mp.solutions.hands`
- OpenCV for webcam capture, drawing, display
- NumPy (pinned `<2` — see Known Bugs)
- ROS2 Humble (`rclpy`), publishing `sensor_msgs/JointState`
- `robot_state_publisher` + RViz2 for visualization
- DexHand open-source hand package (`dexhand_ws`, `dexhand_description`)

## Pipeline

1. Webcam frame → MediaPipe HandLandmarker → 21 3D hand landmarks
2. Per-finger joint angles computed from landmark triplets (vector angle at each joint)
3. Two-pose calibration (OPEN HAND / MAKE FIST) normalizes raw degrees to 0-1,
   personalized per session/per hand
4. One-euro filter per joint smooths webcam jitter without adding lag
5. Normalized values mapped to DexHand's URDF joint names and radian ranges
6. Published as `sensor_msgs/JointState` on `/joint_states`
7. `robot_state_publisher` + RViz2 subscribe and render the URDF live

Thumb is handled separately from the other four fingers: it uses two flexion
joints (MCP + IP, not just one) plus a palm-plane opposition angle (cross
product of two in-palm vectors gives the palm normal; the angle between the
thumb's direction and that plane drives `thumb_yaw`), calibrated with a third
pose pair (thumb out / thumb across palm). This is necessary because the
thumb's opposition motion is kinematically different from the other fingers'
simple curl — mapping it like the other fingers looked visibly wrong.

## Setup (fresh machine / fresh clone)

```bash
git clone <your-repo-url>
cd robotarm
python3 -m venv venv
source venv/bin/activate
pip install "numpy<2" mediapipe opencv-python
wget -O hand_landmarker.task https://storage.googleapis.com/mediapipe-models/hand_landmarker/hand_landmarker/float16/1/hand_landmarker.task
```

### DexHand dependency

This project drives an external URDF/simulation package, not included in this
repo: **DexHand**, an open-source 3D-printable dexterous robotic hand.
- Project homepage: https://www.dexhand.org
- ROS2 packages: https://github.com/iotdesignshop/dexhand_ros2_meta
- URDF/RViz2 package specifically: https://github.com/iotdesignshop/dexhand_description
- **License:** DexHand is licensed under CC BY-NC-SA 4.0
  (https://creativecommons.org/licenses/by-nc-sa/4.0/). This project uses the
  unmodified DexHand URDF/description as a target model for a separate
  vision-teleoperation pipeline; no DexHand design files are redistributed
  in this repository.

To set it up in a fresh `dexhand_ws` workspace:
```bash
mkdir -p ~/dexhand_ws/src
cd ~/dexhand_ws/src
git clone https://github.com/iotdesignshop/dexhand_description.git
cd ~/dexhand_ws
rosdep install -i --from-path src --rosdistro humble -y
colcon build
source install/setup.bash
```

Run `git remote -v` inside `~/dexhand_ws/src/dexhand_description` to confirm
which exact fork/version you're using — DexHand has a V1 and a newer V2
(`dexhandv2_description`) with different URDF layouts, and this project's
joint name mapping (in `dexhand_teleop.py`) is written against whichever
version was used during development. If you're not sure which one you have,
check for `dexhand-right.xacro` (V1 naming) vs `dexhand_cobot_right.urdf`
or `dexhand_right.urdf` (V2 naming) in the `urdf/` folder.


## How to run (every time)

**Terminal 1 — RViz + robot state publisher:**
```bash
cd ~/dexhand_ws
source install/setup.bash
ros2 run robot_state_publisher robot_state_publisher --ros-args -p robot_description:="$(xacro ~/dexhand_ws/src/dexhand_description/urdf/dexhand-right.xacro)" &
rviz2 -d ~/dexhand_ws/src/dexhand_description/rviz/urdf.rviz
```

**Terminal 2 — the tracking script:**
```bash
cd ~/robotarm
source venv/bin/activate
source ~/dexhand_ws/install/setup.bash
python3 dexhand_teleop.py
```

Do **not** use `ros2 launch dexhand_description display.launch.py` — see Known
Bugs below for why.

On startup: follow the OPEN HAND / MAKE FIST / THUMB OUT / THUMB ACROSS PALM
prompts (4 seconds each), then live tracking begins. Press `q` in the video
window to quit.

**Sanity check if anything looks wrong:** `ros2 topic info /joint_states -v`
should show exactly 1 publisher (`dexhand_teleop_node`). If it shows 2,
something is launching an extra `joint_state_publisher` — see bug #6 below.

## Known Bugs & Fixes

1. **NumPy 1.x/2.x ABI clash** on `import mediapipe` — mediapipe pulled NumPy
   2.x while system matplotlib was built against 1.x. Fixed by isolating in a
   venv and pinning `numpy<2`.

2. **`mp.solutions.hands` doesn't exist** — deprecated since March 2023;
   current MediaPipe only exposes the Tasks API. Rewrote using `HandLandmarker`
   with a downloaded `.task` model file.

3. **"Input timestamp must be monotonically increasing"** — calibration and
   the main loop used separate/reset timestamp counters. Fixed by using real
   wall-clock `time.time()*1000` everywhere, with a `last_timestamp` guard.

4. **`rclpy.spin_some` doesn't exist** — correct call is
   `rclpy.spin_once(node, timeout_sec=...)`.

5. **DIP joint stuck near max even when curled** — not a code bug, a MediaPipe
   limitation: when a fingertip curls toward the camera, 2D projection
   foreshortens and the landmark becomes unreliable at that angle. Documented,
   not fully solved.

6. **The big one: "glitching, closed to open in milliseconds."** Chased
   through several rounds of increasingly complex software-side fixes
   (confidence thresholds, calibration range floor, a slew-rate limiter, a
   full rewrite to 3D coordinates) — none of which were the actual cause.
   **Root cause**, found via `ros2 topic info /joint_states -v`: **two
   publishers on `/joint_states`.** `ros2 launch dexhand_description
   display.launch.py` internally starts a generic `joint_state_publisher`
   node that publishes default/zero joint positions on a timer —
   `gui:=false` only hides its slider window, it does not stop the node.
   RViz rendered whichever publisher's message arrived last, alternating
   between real tracked data and the default pose every few milliseconds.
   **Fix:** stopped using `display.launch.py`; launch `robot_state_publisher`
   and `rviz2` manually and separately so the script is the only publisher.

7. **Thumb was inaccurate** — originally mapped from a single IP-flexion
   angle copied onto three joints, with yaw/roll hardcoded to zero, so the
   thumb could flex slightly but never actually oppose. Fixed per the
   Pipeline section above.

## Current Limitations

- Simulation only — no hardware yet
- Currently a standalone script + venv, not a proper ROS2 package (no
  `package.xml` / `setup.py` / entry points)
- DIP joint angle degrades when fingers curl toward the camera (monocular
  self-occlusion, see bug #5)
- Single RGB webcam only — no absolute depth, so this approach would not
  extend to full-arm position control without a depth camera

## Roadmap

- [ ] Package as a proper ROS2 package
- [ ] Swap the RViz-only pipeline for a `ros2_control` hardware interface
      once the 3D-printed hand is available
- [ ] Re-evaluate whether the calibration range floor is still needed now
      that the publisher-conflict bug (root cause of most instability) is fixed
