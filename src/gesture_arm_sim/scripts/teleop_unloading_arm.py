#!/home/shaik/mp_venv/bin/python3
import sys
if "/home/shaik/mp_venv/lib/python3.12/site-packages" not in sys.path:
    sys.path.insert(0, "/home/shaik/mp_venv/lib/python3.12/site-packages")
"""
Dedicated Teleoperation for Station 2 (Unloading Arm)
Controls ONLY /unloading_arm/... controllers.
The Loading Arm is completely untouched.
"""
import os
import sys
import time
import argparse
import cv2
import mediapipe as mp
from mediapipe.tasks import python as mp_python
from mediapipe.tasks.python import vision as mp_vision
import numpy as np
import rclpy
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from std_msgs.msg import String
from std_srvs.srv import Trigger, SetBool
from builtin_interfaces.msg import Duration

HAND_CONNECTIONS = [
    (0, 1), (1, 2), (2, 3), (3, 4),
    (0, 5), (5, 6), (6, 7), (7, 8),
    (5, 9), (9, 10), (10, 11), (11, 12),
    (9, 13), (13, 14), (14, 15), (15, 16),
    (13, 17), (17, 18), (18, 19), (19, 20),
    (0, 17),
]

ARM_JOINTS = ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_pitch']
GRIP_JOINTS = ['finger_left', 'finger_right']

GRIP_OPEN = 0.002
GRIP_CLOSE = 0.068

# Waypoints for Unloading Arm (Station 2)
# AMR Cargo Bed is at pan = +0.50 rad; Outbound Table is at pan = -0.50 rad
POSE_HOME = np.array([0.0, 0.30, 0.55, 0.25], dtype=float)
POSE_BEND = np.array([0.0, 0.78, 1.18, -0.30], dtype=float)

# Spot A (Delivery Car AMR Flat Platform: pan = +0.50 rad)
POSE_CAR_HI = np.array([0.50, 0.28, 0.52, 0.25], dtype=float)
POSE_CAR_LO = np.array([0.50, 0.78, 1.15, -0.25], dtype=float)

# Spot B (Outbound Destination Table: pan = -0.50 rad)
POSE_TABLE_HI = np.array([-0.50, 0.28, 0.52, 0.25], dtype=float)
POSE_TABLE_LO = np.array([-0.50, 0.78, 1.15, -0.25], dtype=float)


def map_range(val, in_min, in_max, out_min, out_max):
    if in_max == in_min:
        return out_min
    val = max(in_min, min(in_max, val))
    return out_min + (val - in_min) * (out_max - out_min) / (in_max - in_min)


def draw_hand(frame, landmarks):
    h, w, _ = frame.shape
    pts = []
    for lm in landmarks:
        px = int(lm.x * w)
        py = int(lm.y * h)
        pts.append((px, py))
        cv2.circle(frame, (px, py), 4, (0, 255, 255), -1)
    for a, b in HAND_CONNECTIONS:
        if a < len(pts) and b < len(pts):
            cv2.line(frame, pts[a], pts[b], (255, 180, 0), 2)
    if len(pts) > 8:
        cv2.circle(frame, pts[4], 8, (0, 255, 0), -1)
        cv2.circle(frame, pts[8], 8, (255, 0, 255), -1)
        cv2.line(frame, pts[4], pts[8], (0, 255, 120), 3)


def open_camera():
    for idx in [0, 1, 2]:
        cap = cv2.VideoCapture(idx)
        if cap.isOpened():
            ret, frame = cap.read()
            if ret and frame is not None and frame.size > 0:
                print(f"[INFO] Using webcam index {idx}")
                return cap, idx
        cap.release()
    return None, -1


class UnloadingArmTeleop(Node):
    def __init__(self):
        super().__init__('unloading_arm_teleop')

        self.arm_pub = self.create_publisher(
            JointTrajectory, '/unloading_arm/arm_controller/joint_trajectory', 10
        )
        self.grip_pub = self.create_publisher(
            JointTrajectory, '/unloading_arm/gripper_controller/joint_trajectory', 10
        )
        self.status_pub = self.create_publisher(String, '/unloading_arm/status', 10)

        self.pending_seq = None

        # ROS 2 Services for Unloading Arm
        self.create_service(Trigger, '/unloading_arm/unload_car', self._srv_unload_car)
        self.create_service(Trigger, '/unloading_arm/pick', self._srv_pick)
        self.create_service(Trigger, '/unloading_arm/place', self._srv_place)
        self.create_service(Trigger, '/unloading_arm/home', self._srv_home)
        self.create_service(SetBool, '/unloading_arm/set_gripper', self._srv_grip)

        self.get_logger().info("STATION 2 (UNLOADING ARM) Teleoperation Online. Ready.")

    def _srv_unload_car(self, req, res):
        self.pending_seq = 'unload_car'
        res.success = True
        res.message = "Unloading Arm: Picking Box off AMR Tray -> Placing onto Outbound Table"
        return res

    def _srv_pick(self, req, res):
        self.pending_seq = 'pick'
        res.success = True
        res.message = "Unloading Arm: Picking Box off AMR Tray"
        return res

    def _srv_place(self, req, res):
        self.pending_seq = 'place'
        res.success = True
        res.message = "Unloading Arm: Placing Box onto Outbound Table"
        return res

    def _srv_home(self, req, res):
        self.pending_seq = 'home'
        res.success = True
        res.message = "Unloading Arm: Returning Home"
        return res

    def _srv_grip(self, req, res):
        val = GRIP_CLOSE if req.data else GRIP_OPEN
        self.send_gripper(val, duration_sec=0.25)
        res.success = True
        res.message = f"Unloading Arm Gripper {'CLOSED' if req.data else 'OPEN'}"
        return res

    def send_arm(self, positions, duration_sec=0.25):
        msg = JointTrajectory()
        msg.joint_names = ARM_JOINTS
        pt = JointTrajectoryPoint()
        pt.positions = [float(x) for x in positions]
        sec = int(duration_sec)
        nsec = int((duration_sec - sec) * 1e9)
        pt.time_from_start = Duration(sec=sec, nanosec=nsec)
        msg.points.append(pt)
        self.arm_pub.publish(msg)

    def send_gripper(self, pos, duration_sec=0.20):
        msg = JointTrajectory()
        msg.joint_names = GRIP_JOINTS
        pt = JointTrajectoryPoint()
        pt.positions = [float(pos), float(pos)]
        sec = int(duration_sec)
        nsec = int((duration_sec - sec) * 1e9)
        pt.time_from_start = Duration(sec=sec, nanosec=nsec)
        msg.points.append(pt)
        self.grip_pub.publish(msg)


def main():
    rclpy.init()
    node = UnloadingArmTeleop()

    model_path = os.path.expanduser('~/gesture_arm_ws/hand_landmarker.task')
    options = mp_vision.HandLandmarkerOptions(
        base_options=mp_python.BaseOptions(model_asset_path=model_path),
        running_mode=mp_vision.RunningMode.IMAGE,
        num_hands=1,
        min_hand_detection_confidence=0.25,
        min_hand_presence_confidence=0.25,
        min_tracking_confidence=0.25,
    )
    landmarker = mp_vision.HandLandmarker.create_from_options(options)

    cap, cam_idx = open_camera()
    if cap is None:
        print("[ERROR] No webcam found")
        landmarker.close()
        node.destroy_node()
        rclpy.shutdown()
        return

    arm_target = POSE_HOME.copy()
    arm_cmd = POSE_HOME.copy()
    grip_cmd = GRIP_OPEN

    clutch_hold = False
    auto_seq = None
    seq_step = 0
    seq_timer = 0.0
    last_pub_time = 0.0
    ratio_str = '0.00'

    # Initialize to Home
    node.send_gripper(GRIP_OPEN, duration_sec=0.3)
    node.send_arm(POSE_HOME, duration_sec=0.5)

    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.005)
            now = time.monotonic()

            if node.pending_seq:
                auto_seq = node.pending_seq
                node.pending_seq = None
                seq_step = 0

            ret, frame = cap.read()
            if not ret or frame is None:
                continue

            frame = cv2.flip(frame, 1)
            rgb = np.ascontiguousarray(cv2.cvtColor(frame, cv2.COLOR_BGR2RGB))
            mp_img = mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb)
            res = landmarker.detect(mp_img)

            if res and res.hand_landmarks:
                lm = res.hand_landmarks[0]
                draw_hand(frame, lm)

                wrist = lm[0]
                thumb_tip = lm[4]
                index_tip = lm[8]
                mid_mcp = lm[9]

                hand_scale = max(1e-4, float(np.hypot(mid_mcp.x - wrist.x, mid_mcp.y - wrist.y)))
                pinch_dist = float(np.hypot(index_tip.x - thumb_tip.x, index_tip.y - thumb_tip.y))
                pinch_ratio = pinch_dist / hand_scale
                ratio_str = f'{pinch_ratio:.2f}'

                if auto_seq is None:
                    if pinch_ratio < 0.38:
                        grip_cmd = GRIP_CLOSE
                    elif pinch_ratio > 0.60:
                        grip_cmd = GRIP_OPEN

                    if not clutch_hold:
                        bend_norm = map_range(wrist.y, 0.22, 0.78, 0.0, 1.0)
                        depth_norm = map_range(wrist.z, -0.14, 0.04, 0.0, 1.0)
                        arm_target = np.array([
                            map_range(wrist.x, 0.20, 0.80, -0.95, 0.95),
                            map_range(bend_norm, 0.0, 1.0, 0.15, 0.85),
                            map_range(bend_norm, 0.0, 1.0, 0.30, 1.20),
                            map_range(depth_norm, 0.0, 1.0, -0.35, 0.35),
                        ], dtype=float)

            # --- AUTOMATED SEQUENCES ---
            if auto_seq == 'unload_car' or auto_seq == 'pick':
                if seq_step == 0:
                    grip_cmd = GRIP_OPEN
                    arm_target = POSE_CAR_HI.copy()    # Above car tray
                    seq_timer = now + 1.00
                    seq_step = 1
                elif seq_step == 1 and now >= seq_timer:
                    arm_target = POSE_CAR_LO.copy()    # Grasp box on car
                    seq_timer = now + 1.30
                    seq_step = 2
                elif seq_step == 2 and now >= seq_timer:
                    grip_cmd = GRIP_CLOSE              # Close gripper firmly
                    seq_timer = now + 1.10
                    seq_step = 3
                elif seq_step == 3 and now >= seq_timer:
                    arm_target = POSE_CAR_HI.copy()    # Lift box up
                    seq_timer = now + 1.10
                    if auto_seq == 'pick':
                        seq_step = 8                   # Done if only pick
                    else:
                        seq_step = 4
                elif seq_step == 4 and now >= seq_timer:
                    arm_target = POSE_TABLE_HI.copy()  # Swing across to Outbound Table
                    seq_timer = now + 1.60
                    seq_step = 5
                elif seq_step == 5 and now >= seq_timer:
                    arm_target = POSE_TABLE_LO.copy()  # Lower onto table
                    seq_timer = now + 1.30
                    seq_step = 6
                elif seq_step == 6 and now >= seq_timer:
                    grip_cmd = GRIP_OPEN               # Release box onto table
                    seq_timer = now + 0.90
                    seq_step = 7
                elif seq_step == 7 and now >= seq_timer:
                    arm_target = POSE_TABLE_HI.copy()  # Lift clear
                    seq_timer = now + 1.00
                    seq_step = 8
                elif seq_step == 8 and now >= seq_timer:
                    arm_target = POSE_HOME.copy()      # Return home
                    auto_seq = None

            elif auto_seq == 'place':
                if seq_step == 0:
                    arm_target = POSE_TABLE_HI.copy()
                    seq_timer = now + 1.00
                    seq_step = 1
                elif seq_step == 1 and now >= seq_timer:
                    arm_target = POSE_TABLE_LO.copy()
                    seq_timer = now + 1.30
                    seq_step = 2
                elif seq_step == 2 and now >= seq_timer:
                    grip_cmd = GRIP_OPEN
                    seq_timer = now + 0.90
                    seq_step = 3
                elif seq_step == 3 and now >= seq_timer:
                    arm_target = POSE_TABLE_HI.copy()
                    seq_timer = now + 1.00
                    seq_step = 4
                elif seq_step == 4 and now >= seq_timer:
                    arm_target = POSE_HOME.copy()
                    auto_seq = None

            elif auto_seq == 'home':
                arm_target = POSE_HOME.copy()
                auto_seq = None

            # Stream trajectory to Unloading Arm
            if (now - last_pub_time) >= 0.05:
                arm_cmd = 0.35 * arm_target + 0.65 * arm_cmd
                node.send_arm(arm_cmd, duration_sec=0.25)
                node.send_gripper(grip_cmd, duration_sec=0.20)
                last_pub_time = now

            g_txt = 'CLOSED' if grip_cmd > 0.035 else 'OPEN'
            mode_txt = f'AUTO:{auto_seq.upper()}' if auto_seq else ('CLUTCH' if clutch_hold else 'HAND TRACKING')

            cv2.putText(frame, '>>> STATION 2: OUTBOUND UNLOADING ARM ONLY <<<', (10, 24),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.60, (0, 255, 255), 2)
            cv2.putText(frame, f'Mode: {mode_txt} | Gripper: {g_txt} (T-I={ratio_str})', (10, 50),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.50, (0, 255, 0), 2)
            cv2.putText(frame, '[U]Unload Car  [P]Pick Car  [D]Place Table  [B]Bend  [H]Home  [C]Clutch  [Q]Quit',
                        (10, 76), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (255, 200, 50), 1)

            cv2.imshow('Station 2: Outbound Unloading Arm Teleoperation', frame)

            key = cv2.waitKey(1) & 0xFF
            if key == ord('q'):
                break
            elif key == ord('u'):
                auto_seq = 'unload_car'
                seq_step = 0
                print("[CMD] Triggered Unload Car sequence")
            elif key == ord('p'):
                auto_seq = 'pick'
                seq_step = 0
                print("[CMD] Triggered Pick from Car")
            elif key == ord('d'):
                auto_seq = 'place'
                seq_step = 0
                print("[CMD] Triggered Place onto Outbound Table")
            elif key == ord('b'):
                auto_seq = None
                arm_target = POSE_BEND.copy()
            elif key == ord('h'):
                auto_seq = None
                arm_target = POSE_HOME.copy()
            elif key == ord('g'):
                auto_seq = None
                grip_cmd = GRIP_CLOSE
            elif key == ord('o'):
                auto_seq = None
                grip_cmd = GRIP_OPEN
            elif key == ord('c'):
                clutch_hold = not clutch_hold
                auto_seq = None

            time.sleep(0.01)

    finally:
        landmarker.close()
        cap.release()
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
