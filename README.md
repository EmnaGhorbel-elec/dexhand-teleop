# DexHand Teleoperation

Real-time vision-based teleoperation of a simulated 3D-printed dexterous
robotic hand (DexHand). A single webcam tracks hand landmarks via MediaPipe,
retargets finger joint angles onto the DexHand URDF, and publishes them over
ROS2 to drive a live mirror of the hand in RViz2. No hardware yet — hardware
integration is planned for a later phase.

## Tech Stack

- Python 3.10, isolated in a venv to avoid conflicts with system ROS2 packages
- MediaPipe Tasks API (`HandLandmarker`) 
- OpenCV for webcam capture, drawing, display
- NumPy (pinned `<2`)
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
git clone <https://github.com/EmnaGhorbel-elec/dexhand-teleop>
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

Do **not** use `ros2 launch dexhand_description display.launch.py` 

On startup: follow the OPEN HAND / MAKE FIST / THUMB OUT / THUMB ACROSS PALM
prompts (4 seconds each), then live tracking begins. Press `q` in the video
window to quit.

**Sanity check if anything looks wrong:** `ros2 topic info /joint_states -v`
should show exactly 1 publisher (`dexhand_teleop_node`). If it shows 2,
something is launching an extra `joint_state_publisher`.


## Current Limitations

- Simulation only — no hardware yet
- Currently a standalone script + venv, not a proper ROS2 package (no
  `package.xml` / `setup.py` / entry points)
- Single RGB webcam only — no absolute depth, so this approach would not
  extend to full-arm position control without a depth camera

