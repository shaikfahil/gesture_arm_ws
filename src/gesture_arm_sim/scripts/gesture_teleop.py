#!/home/shaik/mp_venv/bin/python3
import sys
if "/home/shaik/mp_venv/lib/python3.12/site-packages" not in sys.path:
    sys.path.insert(0, "/home/shaik/mp_venv/lib/python3.12/site-packages")
"""
Dual-Arm Warehouse Logistics Teleoperation
Allows controlling Station 1 (Loading Arm) and Station 2 (Unloading Arm) SEPARATELY.
When one arm is active, ZERO commands are sent to the other arm, ensuring
they never move at the same time or interfere with each other.

Usage:
  python3 gesture_teleop.py                  # Interactive dual-arm switcher ([1] Loading, [2] Unloading)
  python3 gesture_teleop.py --arm loading    # Locks to Station 1 (Loading Arm only)
  python3 gesture_teleop.py --arm unloading  # Locks to Station 2 (Unloading Arm only)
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

# Calibrated Waypoints
POSE_HOME = np.array([0.0, 0.30, 0.55, 0.25], dtype=float)
POSE_BEND = np.array([0.0, 0.78, 1.18, -0.30], dtype=float)

# Station 1 (Loading Arm): Table is at -0.50 rad, Car is at +0.50 rad
POSE_LOAD_TABLE_HI = np.array([-0.50, 0.28, 0.52, 0.25], dtype=float)
POSE_LOAD_TABLE_LO = np.array([-0.50, 0.78, 1.15, -0.25], dtype=float)
POSE_LOAD_CAR_HI   = np.array([0.50, 0.28, 0.52, 0.25], dtype=float)
POSE_LOAD_CAR_LO   = np.array([0.50, 0.78, 1.15, -0.25], dtype=float)

# Station 2 (Unloading Arm): Car is at +0.50 rad, Table is at -0.50 rad
POSE_UNLOAD_CAR_HI   = np.array([0.50, 0.28, 0.52, 0.25], dtype=float)
POSE_UNLOAD_CAR_LO   = np.array([0.50, 0.78, 1.15, -0.25], dtype=float)
POSE_UNLOAD_TABLE_HI = np.array([-0.50, 0.28, 0.52, 0.25], dtype=float)
POSE_UNLOAD_TABLE_LO = np.array([-0.50, 0.78, 1.15, -0.25], dtype=float)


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


class DualArmWarehouseTeleop(Node):
    def __init__(self):
        super().__init__('dual_arm_warehouse_teleop')

        # Station 1: Loading Arm Publishers
        self.load_arm_pub = self.create_publisher(
            JointTrajectory, '/loading_arm/arm_controller/joint_trajectory', 10
        )
        self.load_grip_pub = self.create_publisher(
            JointTrajectory, '/loading_arm/gripper_controller/joint_trajectory', 10
        )

        # Station 2: Unloading Arm Publishers
        self.unload_arm_pub = self.create_publisher(
            JointTrajectory, '/unloading_arm/arm_controller/joint_trajectory', 10
        )
        self.unload_grip_pub = self.create_publisher(
            JointTrajectory, '/unloading_arm/gripper_controller/joint_trajectory', 10
        )

        self.status_pub = self.create_publisher(String, '/warehouse/arm_status', 10)

        self.pending_seq = None

        # Loading Arm Services
        self.create_service(Trigger, '/loading_arm/load_car', self._srv_load_car)
        self.create_service(Trigger, '/loading_arm/pick', self._srv_load_pick)
        self.create_service(Trigger, '/loading_arm/place', self._srv_load_place)
        self.create_service(Trigger, '/loading_arm/home', self._srv_load_home)
        self.create_service(SetBool, '/loading_arm/set_gripper', self._srv_load_grip)

        # Unloading Arm Services
        self.create_service(Trigger, '/unloading_arm/unload_car', self._srv_unload_car)
        self.create_service(Trigger, '/unloading_arm/pick', self._srv_unload_pick)
        self.create_service(Trigger, '/unloading_arm/place', self._srv_unload_place)
        self.create_service(Trigger, '/unloading_arm/home', self._srv_unload_home)
        self.create_service(SetBool, '/unloading_arm/set_gripper', self._srv_unload_grip)

        self.get_logger().info("Dual-Arm Teleoperation Ready. Complete isolation mode active.")

    def _srv_load_car(self, req, res):
        self.pending_seq = ('loading', 'load_car')
        res.success = True
        res.message = "Loading Arm: Load Red Box onto AMR"
        return res

    def _srv_load_pick(self, req, res):
        self.pending_seq = ('loading', 'pick')
        res.success = True
        res.message = "Loading Arm: Pick Red Box"
        return res

    def _srv_load_place(self, req, res):
        self.pending_seq = ('loading', 'place')
        res.success = True
        res.message = "Loading Arm: Place Red Box onto AMR"
        return res

    def _srv_load_home(self, req, res):
        self.pending_seq = ('loading', 'home')
        res.success = True
        res.message = "Loading Arm: Returned Home"
        return res

    def _srv_load_grip(self, req, res):
        val = GRIP_CLOSE if req.data else GRIP_OPEN
        self.send_gripper('loading', val, duration_sec=0.25)
        res.success = True
        res.message = f"Loading Arm Gripper {'CLOSED' if req.data else 'OPEN'}"
        return res

    def _srv_unload_car(self, req, res):
        self.pending_seq = ('unloading', 'unload_car')
        res.success = True
        res.message = "Unloading Arm: Unload Box off AMR to Outbound Table"
        return res

    def _srv_unload_pick(self, req, res):
        self.pending_seq = ('unloading', 'pick')
        res.success = True
        res.message = "Unloading Arm: Pick Box off AMR"
        return res

    def _srv_unload_place(self, req, res):
        self.pending_seq = ('unloading', 'place')
        res.success = True
        res.message = "Unloading Arm: Place Box onto Outbound Table"
        return res

    def _srv_unload_home(self, req, res):
        self.pending_seq = ('unloading', 'home')
        res.success = True
        res.message = "Unloading Arm: Returned Home"
        return res

    def _srv_unload_grip(self, req, res):
        val = GRIP_CLOSE if req.data else GRIP_OPEN
        self.send_gripper('unloading', val, duration_sec=0.25)
        res.success = True
        res.message = f"Unloading Arm Gripper {'CLOSED' if req.data else 'OPEN'}"
        return res

    def send_arm(self, arm_name, positions, duration_sec=0.25):
        msg = JointTrajectory()
        msg.joint_names = ARM_JOINTS
        pt = JointTrajectoryPoint()
        pt.positions = [float(x) for x in positions]
        sec = int(duration_sec)
        nsec = int((duration_sec - sec) * 1e9)
        pt.time_from_start = Duration(sec=sec, nanosec=nsec)
        msg.points.append(pt)

        if arm_name == 'loading':
            self.load_arm_pub.publish(msg)
        elif arm_name == 'unloading':
            self.unload_arm_pub.publish(msg)

    def send_gripper(self, arm_name, pos, duration_sec=0.20):
        msg = JointTrajectory()
        msg.joint_names = GRIP_JOINTS
        pt = JointTrajectoryPoint()
        pt.positions = [float(pos), float(pos)]
        sec = int(duration_sec)
        nsec = int((duration_sec - sec) * 1e9)
        pt.time_from_start = Duration(sec=sec, nanosec=nsec)
        msg.points.append(pt)

        if arm_name == 'loading':
            self.load_grip_pub.publish(msg)
        elif arm_name == 'unloading':
            self.unload_grip_pub.publish(msg)

    def publish_status(self, active_arm, mode_str, grip_str):
        msg = String()
        msg.data = f"active_arm={active_arm} | mode={mode_str} | gripper={grip_str}"
        self.status_pub.publish(msg)


def main():
    parser = argparse.ArgumentParser(description="Warehouse Dual-Arm Teleoperation")
    parser.add_argument('--arm', choices=['loading', 'unloading', 'switch'], default='switch',
                        help="Select active arm (default: 'switch' allows toggling with [1] and [2])")
    args, _ = parser.parse_known_args()

    rclpy.init()
    node = DualArmWarehouseTeleop()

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

    active_arm = 'loading' if args.arm != 'unloading' else 'unloading'
    arm_locked = args.arm in ['loading', 'unloading']

    # Independent States
    load_target = POSE_HOME.copy()
    load_cmd = POSE_HOME.copy()
    load_grip = GRIP_OPEN

    unload_target = POSE_HOME.copy()
    unload_cmd = POSE_HOME.copy()
    unload_grip = GRIP_OPEN

    clutch_hold = False
    auto_arm = None
    auto_seq = None
    seq_step = 0
    seq_timer = 0.0
    last_pub_time = 0.0
    last_status_pub = 0.0
    ratio_str = '0.00'

    # Send initial Home command to the active arm only
    if active_arm == 'loading':
        node.send_gripper('loading', GRIP_OPEN, duration_sec=0.3)
        node.send_arm('loading', POSE_HOME, duration_sec=0.5)
    else:
        node.send_gripper('unloading', GRIP_OPEN, duration_sec=0.3)
        node.send_arm('unloading', POSE_HOME, duration_sec=0.5)

    print(f"\n[TELEOP INITIALIZED] Controlling ONLY: {active_arm.upper()}_ARM")
    print("Press [1] for Loading Arm | Press [2] for Unloading Arm\n")

    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.005)
            now = time.monotonic()

            if node.pending_seq:
                arm_req, seq_name = node.pending_seq
                node.pending_seq = None
                auto_arm = arm_req
                auto_seq = seq_name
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

                # Only update the ACTIVE arm
                if auto_seq is None:
                    if pinch_ratio < 0.38:
                        if active_arm == 'loading':
                            load_grip = GRIP_CLOSE
                        else:
                            unload_grip = GRIP_CLOSE
                    elif pinch_ratio > 0.60:
                        if active_arm == 'loading':
                            load_grip = GRIP_OPEN
                        else:
                            unload_grip = GRIP_OPEN

                    if not clutch_hold:
                        bend_norm = map_range(wrist.y, 0.22, 0.78, 0.0, 1.0)
                        depth_norm = map_range(wrist.z, -0.14, 0.04, 0.0, 1.0)
                        mapped_target = np.array([
                            map_range(wrist.x, 0.20, 0.80, -0.95, 0.95),
                            map_range(bend_norm, 0.0, 1.0, 0.15, 0.85),
                            map_range(bend_norm, 0.0, 1.0, 0.30, 1.20),
                            map_range(depth_norm, 0.0, 1.0, -0.35, 0.35),
                        ], dtype=float)

                        if active_arm == 'loading':
                            load_target = mapped_target
                        else:
                            unload_target = mapped_target

            # --- AUTOMATED SEQUENCES ---
            # 1. Loading Arm Sequences
            if auto_arm == 'loading':
                if auto_seq in ['load_car', 'pick']:
                    if seq_step == 0:
                        load_grip = GRIP_OPEN
                        load_target = POSE_LOAD_TABLE_HI.copy()
                        seq_timer = now + 0.85
                        seq_step = 1
                    elif seq_step == 1 and now >= seq_timer:
                        load_target = POSE_LOAD_TABLE_LO.copy()
                        seq_timer = now + 0.85
                        seq_step = 2
                    elif seq_step == 2 and now >= seq_timer:
                        load_grip = GRIP_CLOSE
                        seq_timer = now + 0.70
                        seq_step = 3
                    elif seq_step == 3 and now >= seq_timer:
                        load_target = POSE_LOAD_TABLE_HI.copy()
                        seq_timer = now + 0.80
                        if auto_seq == 'pick':
                            seq_step = 8
                        else:
                            seq_step = 4
                    elif seq_step == 4 and now >= seq_timer:
                        load_target = POSE_LOAD_CAR_HI.copy()
                        seq_timer = now + 1.00
                        seq_step = 5
                    elif seq_step == 5 and now >= seq_timer:
                        load_target = POSE_LOAD_CAR_LO.copy()
                        seq_timer = now + 0.85
                        seq_step = 6
                    elif seq_step == 6 and now >= seq_timer:
                        load_grip = GRIP_OPEN
                        seq_timer = now + 0.60
                        seq_step = 7
                    elif seq_step == 7 and now >= seq_timer:
                        load_target = POSE_LOAD_CAR_HI.copy()
                        seq_timer = now + 0.70
                        seq_step = 8
                    elif seq_step == 8 and now >= seq_timer:
                        load_target = POSE_HOME.copy()
                        auto_seq = None
                        auto_arm = None

                elif auto_seq == 'place':
                    if seq_step == 0:
                        load_target = POSE_LOAD_CAR_HI.copy()
                        seq_timer = now + 0.85
                        seq_step = 1
                    elif seq_step == 1 and now >= seq_timer:
                        load_target = POSE_LOAD_CAR_LO.copy()
                        seq_timer = now + 0.80
                        seq_step = 2
                    elif seq_step == 2 and now >= seq_timer:
                        load_grip = GRIP_OPEN
                        seq_timer = now + 0.60
                        seq_step = 3
                    elif seq_step == 3 and now >= seq_timer:
                        load_target = POSE_LOAD_CAR_HI.copy()
                        seq_timer = now + 0.70
                        seq_step = 4
                    elif seq_step == 4 and now >= seq_timer:
                        load_target = POSE_HOME.copy()
                        auto_seq = None
                        auto_arm = None

                elif auto_seq == 'home':
                    load_target = POSE_HOME.copy()
                    auto_seq = None
                    auto_arm = None

            # 2. Unloading Arm Sequences
            elif auto_arm == 'unloading':
                if auto_seq in ['unload_car', 'pick']:
                    if seq_step == 0:
                        unload_grip = GRIP_OPEN
                        unload_target = POSE_UNLOAD_CAR_HI.copy()
                        seq_timer = now + 0.85
                        seq_step = 1
                    elif seq_step == 1 and now >= seq_timer:
                        unload_target = POSE_UNLOAD_CAR_LO.copy()
                        seq_timer = now + 0.85
                        seq_step = 2
                    elif seq_step == 2 and now >= seq_timer:
                        unload_grip = GRIP_CLOSE
                        seq_timer = now + 0.70
                        seq_step = 3
                    elif seq_step == 3 and now >= seq_timer:
                        unload_target = POSE_UNLOAD_CAR_HI.copy()
                        seq_timer = now + 0.80
                        if auto_seq == 'pick':
                            seq_step = 8
                        else:
                            seq_step = 4
                    elif seq_step == 4 and now >= seq_timer:
                        unload_target = POSE_UNLOAD_TABLE_HI.copy()
                        seq_timer = now + 1.00
                        seq_step = 5
                    elif seq_step == 5 and now >= seq_timer:
                        unload_target = POSE_UNLOAD_TABLE_LO.copy()
                        seq_timer = now + 0.85
                        seq_step = 6
                    elif seq_step == 6 and now >= seq_timer:
                        unload_grip = GRIP_OPEN
                        seq_timer = now + 0.60
                        seq_step = 7
                    elif seq_step == 7 and now >= seq_timer:
                        unload_target = POSE_UNLOAD_TABLE_HI.copy()
                        seq_timer = now + 0.70
                        seq_step = 8
                    elif seq_step == 8 and now >= seq_timer:
                        unload_target = POSE_HOME.copy()
                        auto_seq = None
                        auto_arm = None

                elif auto_seq == 'place':
                    if seq_step == 0:
                        unload_target = POSE_UNLOAD_TABLE_HI.copy()
                        seq_timer = now + 0.85
                        seq_step = 1
                    elif seq_step == 1 and now >= seq_timer:
                        unload_target = POSE_UNLOAD_TABLE_LO.copy()
                        seq_timer = now + 0.80
                        seq_step = 2
                    elif seq_step == 2 and now >= seq_timer:
                        unload_grip = GRIP_OPEN
                        seq_timer = now + 0.60
                        seq_step = 3
                    elif seq_step == 3 and now >= seq_timer:
                        unload_target = POSE_UNLOAD_TABLE_HI.copy()
                        seq_timer = now + 0.70
                        seq_step = 4
                    elif seq_step == 4 and now >= seq_timer:
                        unload_target = POSE_HOME.copy()
                        auto_seq = None
                        auto_arm = None

                elif auto_seq == 'home':
                    unload_target = POSE_HOME.copy()
                    auto_seq = None
                    auto_arm = None

            # --- PUBLISH TRAJECTORY ONLY TO THE ACTIVE / RUNNING ARM ---
            if (now - last_pub_time) >= 0.05:
                # If an autonomous sequence is running for a specific arm, send to that arm
                arm_to_command = auto_arm if auto_arm else active_arm

                if arm_to_command == 'loading':
                    load_cmd = 0.35 * load_target + 0.65 * load_cmd
                    node.send_arm('loading', load_cmd, duration_sec=0.25)
                    node.send_gripper('loading', load_grip, duration_sec=0.20)
                elif arm_to_command == 'unloading':
                    unload_cmd = 0.35 * unload_target + 0.65 * unload_cmd
                    node.send_arm('unloading', unload_cmd, duration_sec=0.25)
                    node.send_gripper('unloading', unload_grip, duration_sec=0.20)

                last_pub_time = now

            # On-screen HUD
            cur_grip = load_grip if active_arm == 'loading' else unload_grip
            g_txt = 'CLOSED' if cur_grip > 0.035 else 'OPEN'
            mode_txt = f'AUTO:{auto_seq.upper()}' if auto_seq else ('CLUTCH' if clutch_hold else 'HAND')
            arm_title = "STATION 1: LOADING ARM" if active_arm == 'loading' else "STATION 2: UNLOADING ARM"
            badge_color = (0, 255, 255) if active_arm == 'loading' else (255, 180, 0)

            if (now - last_status_pub) >= 0.5:
                node.publish_status(active_arm, mode_txt, g_txt)
                last_status_pub = now

            cv2.putText(frame, f'ACTIVE: {arm_title} | {mode_txt}', (10, 26),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.55, badge_color, 2)
            cv2.putText(frame, f'Grip: {g_txt} (T-I={ratio_str}) | [1]Loading Arm  [2]Unloading Arm',
                        (10, 52), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 0), 1)
            if active_arm == 'loading':
                cv2.putText(frame, '[L]Load Car  [P]Pick Table  [D]Place Car  [B]Bend  [H]Home  [C]Clutch  [Q]Quit',
                            (10, 78), cv2.FONT_HERSHEY_SIMPLEX, 0.40, (0, 200, 255), 1)
            else:
                cv2.putText(frame, '[U]Unload Car  [P]Pick Car  [D]Place Table  [B]Bend  [H]Home  [C]Clutch  [Q]Quit',
                            (10, 78), cv2.FONT_HERSHEY_SIMPLEX, 0.40, (0, 200, 255), 1)

            cv2.imshow('Warehouse Logistics Teleoperation (Separate Control)', frame)

            key = cv2.waitKey(1) & 0xFF
            if key == ord('q'):
                break
            elif key == ord('1') and not arm_locked:
                active_arm = 'loading'
                auto_seq = None
                auto_arm = None
                print("[SWITCH] Active control exclusively set to: STATION 1 (LOADING ARM)")
            elif key == ord('2') and not arm_locked:
                active_arm = 'unloading'
                auto_seq = None
                auto_arm = None
                print("[SWITCH] Active control exclusively set to: STATION 2 (UNLOADING ARM)")
            elif key == ord('l'):
                auto_arm = 'loading'
                auto_seq = 'load_car'
                seq_step = 0
                print("[CMD] Triggered Load Car sequence on Loading Arm")
            elif key == ord('u'):
                auto_arm = 'unloading'
                auto_seq = 'unload_car'
                seq_step = 0
                print("[CMD] Triggered Unload Car sequence on Unloading Arm")
            elif key == ord('p'):
                auto_arm = active_arm
                auto_seq = 'pick'
                seq_step = 0
                print(f"[CMD] Triggered Pick for {active_arm} arm")
            elif key == ord('d'):
                auto_arm = active_arm
                auto_seq = 'place'
                seq_step = 0
                print(f"[CMD] Triggered Place for {active_arm} arm")
            elif key == ord('b'):
                auto_seq = None
                auto_arm = None
                if active_arm == 'loading':
                    load_target = POSE_BEND.copy()
                else:
                    unload_target = POSE_BEND.copy()
            elif key == ord('h'):
                auto_seq = None
                auto_arm = None
                if active_arm == 'loading':
                    load_target = POSE_HOME.copy()
                else:
                    unload_target = POSE_HOME.copy()
            elif key == ord('g'):
                auto_seq = None
                if active_arm == 'loading':
                    load_grip = GRIP_CLOSE
                else:
                    unload_grip = GRIP_CLOSE
            elif key == ord('o'):
                auto_seq = None
                if active_arm == 'loading':
                    load_grip = GRIP_OPEN
                else:
                    unload_grip = GRIP_OPEN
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
