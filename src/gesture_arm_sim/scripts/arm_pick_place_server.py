#!/usr/bin/env python3
"""
Dedicated Automated Pick & Place Service Server for Station 1 & Station 2
Provides standard ROS 2 services to trigger autonomous pick & place sequences
without requiring a webcam or teleoperation GUI to be open.

Services provided:
  /loading_arm/load_car       (std_srvs/Trigger) : Pick Red Box from Supply Table -> Place onto AMR Car
  /loading_arm/pick           (std_srvs/Trigger) : Pick Red Box from Supply Table
  /loading_arm/place          (std_srvs/Trigger) : Place onto AMR Car
  /loading_arm/home           (std_srvs/Trigger) : Return Loading Arm to Home pose
  /loading_arm/set_gripper    (std_srvs/SetBool) : Open (False) or Close (True) Gripper

  /unloading_arm/unload_car   (std_srvs/Trigger) : Pick Box from AMR Car -> Place onto Outbound Table
  /unloading_arm/pick         (std_srvs/Trigger) : Pick Box from AMR Car
  /unloading_arm/place        (std_srvs/Trigger) : Place Box onto Outbound Table
  /unloading_arm/home         (std_srvs/Trigger) : Return Unloading Arm to Home pose
  /unloading_arm/set_gripper  (std_srvs/SetBool) : Open (False) or Close (True) Gripper
"""

import time
import threading
import numpy as np
import rclpy
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from std_srvs.srv import Trigger, SetBool
from builtin_interfaces.msg import Duration

ARM_JOINTS = ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_pitch']
GRIP_JOINTS = ['finger_left', 'finger_right']

GRIP_OPEN = 0.002
GRIP_CLOSE = 0.068

# Calibrated Waypoints (Vertical descent wrist_pitch = -0.25 rad)
POSE_HOME = np.array([0.0, 0.30, 0.55, 0.25], dtype=float)

# Station 1 (Loading Arm): Supply Table at -0.50 rad, Car at +0.50 rad
POSE_LOAD_TABLE_HI = np.array([-0.50, 0.28, 0.52, 0.25], dtype=float)
POSE_LOAD_TABLE_LO = np.array([-0.50, 0.78, 1.15, -0.25], dtype=float)
POSE_LOAD_CAR_HI   = np.array([0.50, 0.28, 0.52, 0.25], dtype=float)
POSE_LOAD_CAR_LO   = np.array([0.50, 0.78, 1.15, -0.25], dtype=float)

# Station 2 (Unloading Arm): Car at +0.50 rad, Outbound Table at -0.50 rad
POSE_UNLOAD_CAR_HI   = np.array([0.50, 0.28, 0.52, 0.25], dtype=float)
POSE_UNLOAD_CAR_LO   = np.array([0.50, 0.78, 1.15, -0.25], dtype=float)
POSE_UNLOAD_TABLE_HI = np.array([-0.50, 0.28, 0.52, 0.25], dtype=float)
POSE_UNLOAD_TABLE_LO = np.array([-0.50, 0.78, 1.15, -0.25], dtype=float)


class ArmPickPlaceServer(Node):
    def __init__(self):
        super().__init__('arm_pick_place_server')
        self.lock = threading.Lock()

        # Publishers for Station 1 (Loading Arm)
        self.load_arm_pub = self.create_publisher(
            JointTrajectory, '/loading_arm/arm_controller/joint_trajectory', 10
        )
        self.load_grip_pub = self.create_publisher(
            JointTrajectory, '/loading_arm/gripper_controller/joint_trajectory', 10
        )

        # Publishers for Station 2 (Unloading Arm)
        self.unload_arm_pub = self.create_publisher(
            JointTrajectory, '/unloading_arm/arm_controller/joint_trajectory', 10
        )
        self.unload_grip_pub = self.create_publisher(
            JointTrajectory, '/unloading_arm/gripper_controller/joint_trajectory', 10
        )

        # Services for Station 1
        self.create_service(Trigger, '/loading_arm/load_car', self._srv_load_car)
        self.create_service(Trigger, '/loading_arm/pick', self._srv_load_pick)
        self.create_service(Trigger, '/loading_arm/place', self._srv_load_place)
        self.create_service(Trigger, '/loading_arm/home', self._srv_load_home)
        self.create_service(SetBool, '/loading_arm/set_gripper', self._srv_load_gripper)

        # Services for Station 2
        self.create_service(Trigger, '/unloading_arm/unload_car', self._srv_unload_car)
        self.create_service(Trigger, '/unloading_arm/pick', self._srv_unload_pick)
        self.create_service(Trigger, '/unloading_arm/place', self._srv_unload_place)
        self.create_service(Trigger, '/unloading_arm/home', self._srv_unload_home)
        self.create_service(SetBool, '/unloading_arm/set_gripper', self._srv_unload_gripper)

        self.get_logger().info("=" * 60)
        self.get_logger().info("AUTOMATED PICK & PLACE SERVER ACTIVE")
        self.get_logger().info("Ready for /loading_arm and /unloading_arm commands.")
        self.get_logger().info("=" * 60)

    # --- Low-level Trajectory Publisher Helpers ---
    def send_arm(self, pub, positions, duration_sec=1.0):
        msg = JointTrajectory()
        msg.joint_names = ARM_JOINTS
        pt = JointTrajectoryPoint()
        pt.positions = [float(x) for x in positions]
        sec = int(duration_sec)
        nsec = int((duration_sec - sec) * 1e9)
        pt.time_from_start = Duration(sec=sec, nanosec=nsec)
        msg.points.append(pt)
        pub.publish(msg)

    def send_gripper(self, pub, pos, duration_sec=0.5):
        msg = JointTrajectory()
        msg.joint_names = GRIP_JOINTS
        pt = JointTrajectoryPoint()
        pt.positions = [float(pos), float(pos)]
        sec = int(duration_sec)
        nsec = int((duration_sec - sec) * 1e9)
        pt.time_from_start = Duration(sec=sec, nanosec=nsec)
        msg.points.append(pt)
        pub.publish(msg)

    # --- Station 1: Loading Arm Execution Thread ---
    def _execute_load_car(self):
        with self.lock:
            self.get_logger().info("[LOADING ARM] Starting pick and place sequence onto AMR...")
            # 1. Open gripper & Hover over Supply Table
            self.send_gripper(self.load_grip_pub, GRIP_OPEN, duration_sec=0.6)
            self.send_arm(self.load_arm_pub, POSE_LOAD_TABLE_HI, duration_sec=1.2)
            time.sleep(1.4)

            # 2. Lower to Grasp Red Box
            self.send_arm(self.load_arm_pub, POSE_LOAD_TABLE_LO, duration_sec=1.2)
            time.sleep(1.4)

            # 3. Firmly close gripper
            self.send_gripper(self.load_grip_pub, GRIP_CLOSE, duration_sec=0.8)
            time.sleep(1.1)

            # 4. Lift Red Box clear of adjacent boxes
            self.send_arm(self.load_arm_pub, POSE_LOAD_TABLE_HI, duration_sec=1.2)
            time.sleep(1.3)

            # 5. Swing arm across to Delivery Car Bed
            self.send_arm(self.load_arm_pub, POSE_LOAD_CAR_HI, duration_sec=1.6)
            time.sleep(1.8)

            # 6. Lower payload onto flat friction bed
            self.send_arm(self.load_arm_pub, POSE_LOAD_CAR_LO, duration_sec=1.2)
            time.sleep(1.4)

            # 7. Release gripper
            self.send_gripper(self.load_grip_pub, GRIP_OPEN, duration_sec=0.8)
            time.sleep(1.0)

            # 8. Lift clear
            self.send_arm(self.load_arm_pub, POSE_LOAD_CAR_HI, duration_sec=1.0)
            time.sleep(1.1)

            # 9. Return Home stowed
            self.send_arm(self.load_arm_pub, POSE_HOME, duration_sec=1.2)
            time.sleep(1.2)
            self.get_logger().info("[LOADING ARM] Sequence complete! Red Box is secured on AMR tray.")

    # --- Station 2: Unloading Arm Execution Thread ---
    def _execute_unload_car(self):
        with self.lock:
            self.get_logger().info("[UNLOADING ARM] Starting pick and place sequence off AMR...")
            # 1. Open gripper & Hover above AMR Bed
            self.send_gripper(self.unload_grip_pub, GRIP_OPEN, duration_sec=0.6)
            self.send_arm(self.unload_arm_pub, POSE_UNLOAD_CAR_HI, duration_sec=1.2)
            time.sleep(1.4)

            # 2. Lower to Grasp Red Box on AMR
            self.send_arm(self.unload_arm_pub, POSE_UNLOAD_CAR_LO, duration_sec=1.2)
            time.sleep(1.4)

            # 3. Firmly close gripper
            self.send_gripper(self.unload_grip_pub, GRIP_CLOSE, duration_sec=0.8)
            time.sleep(1.1)

            # 4. Lift box clear of AMR
            self.send_arm(self.unload_arm_pub, POSE_UNLOAD_CAR_HI, duration_sec=1.2)
            time.sleep(1.3)

            # 5. Swing across to Outbound Sorting Table
            self.send_arm(self.unload_arm_pub, POSE_UNLOAD_TABLE_HI, duration_sec=1.6)
            time.sleep(1.8)

            # 6. Lower onto Outbound Table
            self.send_arm(self.unload_arm_pub, POSE_UNLOAD_TABLE_LO, duration_sec=1.2)
            time.sleep(1.4)

            # 7. Release gripper
            self.send_gripper(self.unload_grip_pub, GRIP_OPEN, duration_sec=0.8)
            time.sleep(1.0)

            # 8. Lift clear
            self.send_arm(self.unload_arm_pub, POSE_UNLOAD_TABLE_HI, duration_sec=1.0)
            time.sleep(1.1)

            # 9. Return Home stowed
            self.send_arm(self.unload_arm_pub, POSE_HOME, duration_sec=1.2)
            time.sleep(1.2)
            self.get_logger().info("[UNLOADING ARM] Sequence complete! Box safely placed on Outbound Table.")

    # --- Service Callbacks ---
    def _srv_load_car(self, req, res):
        threading.Thread(target=self._execute_load_car, daemon=True).start()
        res.success = True
        res.message = "Loading Arm: Executing automated Pick (Supply Table) -> Place (AMR Bed)"
        return res

    def _srv_load_pick(self, req, res):
        def _pick():
            with self.lock:
                self.send_gripper(self.load_grip_pub, GRIP_OPEN, 0.5)
                self.send_arm(self.load_arm_pub, POSE_LOAD_TABLE_HI, 1.2)
                time.sleep(1.3)
                self.send_arm(self.load_arm_pub, POSE_LOAD_TABLE_LO, 1.2)
                time.sleep(1.3)
                self.send_gripper(self.load_grip_pub, GRIP_CLOSE, 0.8)
                time.sleep(1.0)
                self.send_arm(self.load_arm_pub, POSE_LOAD_TABLE_HI, 1.2)
        threading.Thread(target=_pick, daemon=True).start()
        res.success = True
        res.message = "Loading Arm: Picked box from table"
        return res

    def _srv_load_place(self, req, res):
        def _place():
            with self.lock:
                self.send_arm(self.load_arm_pub, POSE_LOAD_CAR_HI, 1.4)
                time.sleep(1.5)
                self.send_arm(self.load_arm_pub, POSE_LOAD_CAR_LO, 1.2)
                time.sleep(1.3)
                self.send_gripper(self.load_grip_pub, GRIP_OPEN, 0.8)
                time.sleep(0.9)
                self.send_arm(self.load_arm_pub, POSE_LOAD_CAR_HI, 1.0)
                time.sleep(1.1)
                self.send_arm(self.load_arm_pub, POSE_HOME, 1.2)
        threading.Thread(target=_place, daemon=True).start()
        res.success = True
        res.message = "Loading Arm: Placed box onto car"
        return res

    def _srv_load_home(self, req, res):
        self.send_arm(self.load_arm_pub, POSE_HOME, 1.2)
        res.success = True
        res.message = "Loading Arm returned home"
        return res

    def _srv_load_gripper(self, req, res):
        val = GRIP_CLOSE if req.data else GRIP_OPEN
        self.send_gripper(self.load_grip_pub, val, 0.4)
        res.success = True
        res.message = f"Loading Arm Gripper {'CLOSED' if req.data else 'OPEN'}"
        return res

    def _srv_unload_car(self, req, res):
        threading.Thread(target=self._execute_unload_car, daemon=True).start()
        res.success = True
        res.message = "Unloading Arm: Executing automated Pick (AMR Bed) -> Place (Outbound Table)"
        return res

    def _srv_unload_pick(self, req, res):
        def _pick():
            with self.lock:
                self.send_gripper(self.unload_grip_pub, GRIP_OPEN, 0.5)
                self.send_arm(self.unload_arm_pub, POSE_UNLOAD_CAR_HI, 1.2)
                time.sleep(1.3)
                self.send_arm(self.unload_arm_pub, POSE_UNLOAD_CAR_LO, 1.2)
                time.sleep(1.3)
                self.send_gripper(self.unload_grip_pub, GRIP_CLOSE, 0.8)
                time.sleep(1.0)
                self.send_arm(self.unload_arm_pub, POSE_UNLOAD_CAR_HI, 1.2)
        threading.Thread(target=_pick, daemon=True).start()
        res.success = True
        res.message = "Unloading Arm: Picked box off car"
        return res

    def _srv_unload_place(self, req, res):
        def _place():
            with self.lock:
                self.send_arm(self.unload_arm_pub, POSE_UNLOAD_TABLE_HI, 1.4)
                time.sleep(1.5)
                self.send_arm(self.unload_arm_pub, POSE_UNLOAD_TABLE_LO, 1.2)
                time.sleep(1.3)
                self.send_gripper(self.unload_grip_pub, GRIP_OPEN, 0.8)
                time.sleep(0.9)
                self.send_arm(self.unload_arm_pub, POSE_UNLOAD_TABLE_HI, 1.0)
                time.sleep(1.1)
                self.send_arm(self.unload_arm_pub, POSE_HOME, 1.2)
        threading.Thread(target=_place, daemon=True).start()
        res.success = True
        res.message = "Unloading Arm: Placed box onto table"
        return res

    def _srv_unload_home(self, req, res):
        self.send_arm(self.unload_arm_pub, POSE_HOME, 1.2)
        res.success = True
        res.message = "Unloading Arm returned home"
        return res

    def _srv_unload_gripper(self, req, res):
        val = GRIP_CLOSE if req.data else GRIP_OPEN
        self.send_gripper(self.unload_grip_pub, val, 0.4)
        res.success = True
        res.message = f"Unloading Arm Gripper {'CLOSED' if req.data else 'OPEN'}"
        return res


def main(args=None):
    rclpy.init(args=args)
    node = ArmPickPlaceServer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
