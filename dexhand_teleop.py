import cv2
import mediapipe as mp
import numpy as np
import time
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Header
from mediapipe.tasks import python
from mediapipe.tasks.python import vision

# --- ONE EURO FILTER ---
class OneEuroFilter:
    def __init__(self, freq=30.0, min_cutoff=1.0, beta=0.3, d_cutoff=1.0):
        self.freq = freq
        self.min_cutoff = min_cutoff
        self.beta = beta
        self.d_cutoff = d_cutoff
        self.x_prev = None
        self.dx_prev = 0.0
        self.t_prev = None

    def _alpha(self, cutoff, dt):
        tau = 1.0 / (2 * np.pi * cutoff)
        return 1.0 / (1.0 + tau / dt)

    def filter(self, x, t):
        if self.t_prev is None:
            self.x_prev = x
            self.t_prev = t
            return x
        dt = max(t - self.t_prev, 1e-6)
        dx = (x - self.x_prev) / dt
        a_d = self._alpha(self.d_cutoff, dt)
        dx_smoothed = a_d * dx + (1 - a_d) * self.dx_prev
        cutoff = self.min_cutoff + self.beta * abs(dx_smoothed)
        a = self._alpha(cutoff, dt)
        x_smoothed = a * x + (1 - a) * self.x_prev
        self.x_prev = x_smoothed
        self.dx_prev = dx_smoothed
        self.t_prev = t
        return x_smoothed

# --- ROS 2 NODE ---
class DexHandPublisher(Node):
    def __init__(self):
        super().__init__('dexhand_teleop_node')
        self.publisher = self.create_publisher(JointState, 'joint_states', 10)

    def publish_joints(self, joint_dict):
        msg = JointState()
        msg.header = Header()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(joint_dict.keys())
        msg.position = [float(v) for v in joint_dict.values()]
        self.publisher.publish(msg)

FINGER_JOINTS = {
    'thumb_ip': (2, 3, 4),
    'index_mcp': (0, 5, 6), 'index_pip': (5, 6, 7), 'index_dip': (6, 7, 8),
    'middle_mcp': (0, 9, 10), 'middle_pip': (9, 10, 11), 'middle_dip': (10, 11, 12),
    'ring_mcp': (0, 13, 14), 'ring_pip': (13, 14, 15), 'ring_dip': (14, 15, 16),
    'pinky_mcp': (0, 17, 18), 'pinky_pip': (17, 18, 19), 'pinky_dip': (18, 19, 20),
}

# Finger connections (drawn thin) vs palm connections (drawn thick/bright, per request)
FINGER_LINES = [
    (0,1),(1,2),(2,3),(3,4),
    (0,5),(5,6),(6,7),(7,8),
    (0,9),(9,10),(10,11),(11,12),
    (0,13),(13,14),(14,15),(15,16),
    (0,17),(17,18),(18,19),(19,20),
]
PALM_LINES = [(5,9),(9,13),(13,17),(0,5),(0,17)]

WINDOW_NAME = "DexHand Teleop"
DOT_RADIUS = 7  # bigger landmark dots

def calculate_angle_3d(a, b, c):
    a, b, c = np.array(a), np.array(b), np.array(c)
    v1, v2 = a - b, c - b
    norm1, norm2 = np.linalg.norm(v1), np.linalg.norm(v2)
    if norm1 < 1e-6 or norm2 < 1e-6:
        return 180.0
    cos_angle = np.dot(v1, v2) / (norm1 * norm2)
    return np.degrees(np.arccos(np.clip(cos_angle, -1.0, 1.0)))

def draw_skeleton(frame, points_px):
    for start, end in FINGER_LINES:
        cv2.line(frame, points_px[start], points_px[end], (0, 200, 0), 2)
    for start, end in PALM_LINES:
        cv2.line(frame, points_px[start], points_px[end], (0, 255, 255), 3)  # bright, thicker palm lines
    for x, y in points_px:
        cv2.circle(frame, (x, y), DOT_RADIUS, (0, 0, 255), -1)

def run_calibration(cap, detector, seconds=4, prompt="Hold pose..."):
    print(f"---> Calibration: {prompt} ({seconds}s)")
    samples = {name: [] for name in FINGER_JOINTS}
    start = time.time()
    last_timestamp = 0

    while time.time() - start < seconds:
        success, frame = cap.read()
        if not success:
            continue

        frame = cv2.flip(frame, 1)
        rgb_frame = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        mp_image = mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb_frame)

        current_timestamp = int(time.time() * 1000)
        if current_timestamp <= last_timestamp:
            current_timestamp = last_timestamp + 1
        last_timestamp = current_timestamp

        result = detector.detect_for_video(mp_image, current_timestamp)

        h, w, _ = frame.shape
        if result.hand_landmarks:
            points_3d = [(lm.x, lm.y, lm.z) for lm in result.hand_landmarks[0]]
            points_px = [(int(lm.x * w), int(lm.y * h)) for lm in result.hand_landmarks[0]]
            draw_skeleton(frame, points_px)
            for name, (a, b, c) in FINGER_JOINTS.items():
                samples[name].append(calculate_angle_3d(points_3d[a], points_3d[b], points_3d[c]))

        cv2.putText(frame, prompt, (20, 50), cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 255), 2)
        cv2.imshow(WINDOW_NAME, frame)
        cv2.waitKey(1)

    return {name: (min(v), max(v)) if v else (0, 180) for name, v in samples.items()}

rclpy.init()
ros_node = DexHandPublisher()

base_options = python.BaseOptions(model_asset_path='hand_landmarker.task')
options = vision.HandLandmarkerOptions(
    base_options=base_options,
    running_mode=vision.RunningMode.VIDEO,
    num_hands=1,
    min_hand_detection_confidence=0.5,
    min_hand_presence_confidence=0.5,
    min_tracking_confidence=0.5
)
detector = vision.HandLandmarker.create_from_options(options)

cap = cv2.VideoCapture(0)
cv2.namedWindow(WINDOW_NAME, cv2.WINDOW_NORMAL)

open_ranges = run_calibration(cap, detector, seconds=4, prompt="OPEN HAND")
fist_ranges = run_calibration(cap, detector, seconds=4, prompt="MAKE FIST")

calib = {}
for name in FINGER_JOINTS:
    lo = min(open_ranges[name][0], fist_ranges[name][0])
    hi = max(open_ranges[name][1], fist_ranges[name][1])
    if (hi - lo) < 25.0:
        mid = (hi + lo) / 2.0
        lo, hi = max(0, mid - 12.5), min(180, mid + 12.5)
    calib[name] = (lo, hi)

filters = {name: OneEuroFilter() for name in FINGER_JOINTS}
last_timestamp = 0

last_valid_joints = {
    'index_yaw': 0.0, 'middle_yaw': 0.0, 'ring_yaw': 0.0, 'pinky_yaw': 0.0,
    'thumb_yaw': 0.0, 'thumb_roll': 0.0, 'wrist_yaw': 0.0,
    'wrist_pitch_lower': 0.0, 'wrist_pitch_upper': 0.0,
    'index_pitch': 0.0, 'index_knuckle': 0.0, 'index_tip': 0.0,
    'middle_pitch': 0.0, 'middle_knuckle': 0.0, 'middle_tip': 0.0,
    'ring_pitch': 0.0, 'ring_knuckle': 0.0, 'ring_tip': 0.0,
    'pinky_pitch': 0.0, 'pinky_knuckle': 0.0, 'pinky_tip': 0.0,
    'thumb_pitch': 0.0, 'thumb_knuckle': 0.0, 'thumb_tip': 0.0,
}

print("\n==== LIVE TRACKING STARTED ====")
print("Publishing joint states to ROS 2... Press 'q' on the video window to stop.\n")

while cap.isOpened():
    success, frame = cap.read()
    if not success:
        continue

    frame = cv2.flip(frame, 1)
    rgb_frame = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
    mp_image = mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb_frame)

    current_timestamp = int(time.time() * 1000)
    if current_timestamp <= last_timestamp:
        current_timestamp = last_timestamp + 1
    last_timestamp = current_timestamp

    result = detector.detect_for_video(mp_image, current_timestamp)

    h, w, _ = frame.shape
    if result.hand_landmarks:
        points_3d = [(lm.x, lm.y, lm.z) for lm in result.hand_landmarks[0]]
        points_px = [(int(lm.x * w), int(lm.y * h)) for lm in result.hand_landmarks[0]]
        draw_skeleton(frame, points_px)

        now = time.time()
        angles_filtered = {}
        for name, (a_idx, b_idx, c_idx) in FINGER_JOINTS.items():
            raw = calculate_angle_3d(points_3d[a_idx], points_3d[b_idx], points_3d[c_idx])
            lo, hi = calib[name]
            norm = np.clip((raw - lo) / (hi - lo + 1e-6), 0.0, 1.0)
            angles_filtered[name] = filters[name].filter(norm, now)

        MAX_RAD = 1.4
        target_joint_angles = {
            'index_yaw': 0.0, 'middle_yaw': 0.0, 'ring_yaw': 0.0, 'pinky_yaw': 0.0,
            'thumb_yaw': 0.0, 'thumb_roll': 0.0, 'wrist_yaw': 0.0,
            'wrist_pitch_lower': 0.0, 'wrist_pitch_upper': 0.0,

            'index_pitch': (1.0 - angles_filtered['index_mcp']) * MAX_RAD,
            'index_knuckle': (1.0 - (0.7 * angles_filtered['index_pip'] + 0.3 * angles_filtered['index_dip'])) * MAX_RAD,
            'index_tip': (1.0 - (0.7 * angles_filtered['index_pip'] + 0.3 * angles_filtered['index_dip'])) * MAX_RAD,

            'middle_pitch': (1.0 - angles_filtered['middle_mcp']) * MAX_RAD,
            'middle_knuckle': (1.0 - (0.7 * angles_filtered['middle_pip'] + 0.3 * angles_filtered['middle_dip'])) * MAX_RAD,
            'middle_tip': (1.0 - (0.7 * angles_filtered['middle_pip'] + 0.3 * angles_filtered['middle_dip'])) * MAX_RAD,

            'ring_pitch': (1.0 - angles_filtered['ring_mcp']) * MAX_RAD,
            'ring_knuckle': (1.0 - (0.7 * angles_filtered['ring_pip'] + 0.3 * angles_filtered['ring_dip'])) * MAX_RAD,
            'ring_tip': (1.0 - (0.7 * angles_filtered['ring_pip'] + 0.3 * angles_filtered['ring_dip'])) * MAX_RAD,

            'pinky_pitch': (1.0 - angles_filtered['pinky_mcp']) * MAX_RAD,
            'pinky_knuckle': (1.0 - (0.7 * angles_filtered['pinky_pip'] + 0.3 * angles_filtered['pinky_dip'])) * MAX_RAD,
            'pinky_tip': (1.0 - (0.7 * angles_filtered['pinky_pip'] + 0.3 * angles_filtered['pinky_dip'])) * MAX_RAD,

            'thumb_pitch': (1.0 - angles_filtered['thumb_ip']) * MAX_RAD,
            'thumb_knuckle': (1.0 - angles_filtered['thumb_ip']) * MAX_RAD,
            'thumb_tip': (1.0 - angles_filtered['thumb_ip']) * MAX_RAD,
        }

        last_valid_joints = target_joint_angles
        cv2.putText(frame, "TRACKING ACTIVE", (20, 90), cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 0), 2)
    else:
        cv2.putText(frame, "SEARCHING HAND...", (20, 90), cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 0, 255), 2)

    ros_node.publish_joints(last_valid_joints)
    rclpy.spin_once(ros_node, timeout_sec=0.001)
    cv2.imshow(WINDOW_NAME, frame)

    if cv2.waitKey(1) & 0xFF == ord('q'):
        break

cap.release()
cv2.destroyAllWindows()
rclpy.shutdown()
