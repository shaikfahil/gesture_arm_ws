#!/usr/bin/env python3
import time
import math
import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult


def main():
    rclpy.init()
    navigator = BasicNavigator()

    print("\n=======================================================")
    print("   Warehouse Delivery Car -> Autonomous Nav to Arm")
    print("=======================================================")
    print("[INFO] Waiting for Nav2 stack to become active...")
    navigator.waitUntilNav2Active()
    print("[INFO] Nav2 is active!")

    # Set Nav goal to the AGV Dock beside the Robotic Arm
    # The arm is at (0, 0), and the pick table was at (0.48, 0.26).
    # Docking at (0.48, 0.26, yaw=0.0) places the red box right in the arm's reach!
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

    print(f"[INFO] Sending navigation goal to Arm Dock: ({goal_pose.pose.position.x:.2f}, {goal_pose.pose.position.y:.2f})...")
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
        print("=======================================================")
        print(" [SUCCESS] Delivery car has arrived at the Arm Dock!")
        print(" The red box is positioned right in front of the robotic arm.")
        print(" You can now run gesture_teleop.py to pick & place the box!")
        print("=======================================================\n")
    elif result == TaskResult.CANCELED:
        print("[WARNING] Navigation task was canceled.")
    elif result == TaskResult.FAILED:
        print("[ERROR] Navigation task failed.")
    else:
        print(f"[INFO] Navigation returned status: {result}")

    navigator.lifecycleShutdown()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
