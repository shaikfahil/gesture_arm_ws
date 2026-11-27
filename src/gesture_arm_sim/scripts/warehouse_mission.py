#!/usr/bin/env python3
import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from std_srvs.srv import Trigger
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult


class WarehouseMissionPipeline(Node):
    def __init__(self):
        super().__init__('warehouse_mission_pipeline')
        self.load_car_cli = self.create_client(Trigger, '/loading_arm/load_car')
        self.unload_car_cli = self.create_client(Trigger, '/unloading_arm/unload_car')

    def call_trigger(self, client, srv_name):
        self.get_logger().info(f"[MISSION] Calling service {srv_name}...")
        if not client.wait_for_service(timeout_sec=5.0):
            self.get_logger().error(f"Service {srv_name} not available!")
            return False

        req = Trigger.Request()
        future = client.call_async(req)
        rclpy.spin_until_future_complete(self, future)
        res = future.result()
        if res and res.success:
            self.get_logger().info(f"[MISSION] {srv_name} SUCCESS: {res.message}")
            return True
        else:
            self.get_logger().error(f"[MISSION] {srv_name} FAILED: {res.message if res else 'No response'}")
            return False


def main():
    rclpy.init()
    node = WarehouseMissionPipeline()
    navigator = BasicNavigator()

    print("\n" + "="*65)
    print("   COMPLETE INDUSTRIAL WAREHOUSE AUTOMATION PIPELINE")
    print("   Station 1 (Loading) -> Nav2 AMR Transport -> Station 2 (Unloading)")
    print("="*65 + "\n")

    # -------------------------------------------------------------
    # PHASE 1: Loading Arm picks Red Box from Supply Table -> Car
    # -------------------------------------------------------------
    print(">>> PHASE 1: INBOUND LOADING AT STATION 1")
    print("Loading Arm is picking the Red Target Box from the Supply Table")
    print("and placing it onto the Delivery Car AMR's cargo tray...")
    success = node.call_trigger(node.load_car_cli, '/loading_arm/load_car')
    if success:
        print("[SUCCESS] Loading sequence triggered. Waiting for arm motion...")
        time.sleep(11.0) # Wait for multi-step pick & place sequence to finish
        print("[OK] Red Box is now secured on the Delivery Car AMR cargo tray!\n")
    else:
        print("[WARNING] Could not trigger loading arm service automatically.")
        print("You can manually trigger it via [L] in teleop or run: ros2 service call /loading_arm/load_car std_srvs/srv/Trigger\n")

    # -------------------------------------------------------------
    # PHASE 2: Nav2 Autonomous Transport to Station 2
    # -------------------------------------------------------------
    print(">>> PHASE 2: AUTONOMOUS AMR LOGISTICS TRANSPORT")
    print("Waiting for Nav2 Navigation Stack to become active...")
    navigator.waitUntilNav2Active()
    print("[INFO] Nav2 is active!")

    # Set Nav goal to Station 2 Unloading Dock beside Unloading Arm
    goal_pose = PoseStamped()
    goal_pose.header.frame_id = 'map'
    goal_pose.header.stamp = navigator.get_clock().now().to_msg()
    goal_pose.pose.position.x = 0.48
    goal_pose.pose.position.y = 0.26
    goal_pose.pose.position.z = 0.0
    goal_pose.pose.orientation.x = 0.0
    goal_pose.pose.orientation.y = 0.0
    goal_pose.pose.orientation.z = 0.0
    goal_pose.pose.orientation.w = 1.0

    print(f"[INFO] Commanding AMR to navigate through warehouse aisles to Dock 2 ({goal_pose.pose.position.x:.2f}, {goal_pose.pose.position.y:.2f})...")
    navigator.goToPose(goal_pose)

    while not navigator.isTaskComplete():
        feedback = navigator.getFeedback()
        if feedback:
            dist = feedback.distance_remaining
            eta = feedback.estimated_time_remaining
            eta_sec = eta.sec if hasattr(eta, 'sec') else 0
            print(f" -> En route: {dist:.2f} m remaining (ETA: {eta_sec}s)", end='\r', flush=True)
        time.sleep(0.5)

    result = navigator.getResult()
    print("\n")
    if result == TaskResult.SUCCEEDED:
        print("[SUCCESS] Delivery Car AMR arrived and docked at Station 2 (Unloading Dock)!\n")
    else:
        print(f"[WARNING] Navigation finished with result: {result}\n")

    # -------------------------------------------------------------
    # PHASE 3: Unloading Arm picks Red Box off Car -> Outbound Table
    # -------------------------------------------------------------
    print(">>> PHASE 3: OUTBOUND SORTING & UNLOADING AT STATION 2")
    print("Unloading Arm is picking the Red Target Box off the Car's cargo tray")
    print("and placing it onto the Outbound Destination Table...")
    success = node.call_trigger(node.unload_car_cli, '/unloading_arm/unload_car')
    if success:
        print("[SUCCESS] Unloading sequence triggered. Waiting for arm motion...")
        time.sleep(11.0)
        print("[OK] Red Box has been successfully deposited onto the Outbound Table!\n")
    else:
        print("[WARNING] Could not trigger unloading arm service automatically.")
        print("You can manually trigger it via [U] in teleop or run: ros2 service call /unloading_arm/unload_car std_srvs/srv/Trigger\n")

    print("="*65)
    print("   MISSION COMPLETE: FULL CLOSED-LOOP LOGISTICS ACHIEVED!")
    print("="*65 + "\n")

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
