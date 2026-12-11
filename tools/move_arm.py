#!/usr/bin/env python3
"""Move the UR5e to a named pose and report whether it arrived.

Usage:  python3 move_arm.py ready
        python3 move_arm.py custom 0.5 -1.0 1.0 -1.57 -1.57 0
        python3 move_arm.py gripper open
        python3 move_arm.py gripper close
"""
import sys
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

JOINTS = ["shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
          "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"]
GRIPPER_JOINTS = ["finger_1_joint_1", "finger_2_joint_1", "finger_middle_joint_1"]
GRIPPER_POSES = {
    "open": [0.0495, 0.0495, 0.0495],
    "close": [0.85, 0.85, 0.6],
    "grip": [0.3, 0.3, 0.3],
}
POSES = {
    "home": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    "ready": [0.0, -1.57, 1.57, -1.57, -1.57, 0.0],
    "demo": [0.5, -1.0, 1.0, -1.57, -1.57, 0.0],
}
TOPIC_CMD = "/ur5e/ur_joint_trajectory_controller/joint_trajectory"
TOPIC_STATE = "/ur5e/joint_states"
MOVE_SECONDS = 4
TOLERANCE = 0.02      # radians
TIMEOUT = 15.0        # seconds of wall-clock time


class Mover(Node):
    def __init__(self):
        super().__init__("move_arm")
        self.pub = self.create_publisher(JointTrajectory, TOPIC_CMD, 10)
        self.state = {}
        self.create_subscription(JointState, TOPIC_STATE, self.on_state, 10)

    def on_state(self, msg):
        self.state = dict(zip(msg.name, msg.position))

    def error(self, joints, target):
        if not all(j in self.state for j in joints):
            return None
        return max(abs(self.state[j] - t) for j, t in zip(joints, target))


def main():
    args = sys.argv[1:]
    if not args:
        sys.exit(f"usage: move_arm.py [{'|'.join(POSES)}] or custom <6 angles>")
    joints = JOINTS
    if args[0] == "gripper":
        if len(args) != 2 or args[1] not in GRIPPER_POSES:
            sys.exit(f"usage: move_arm.py gripper [{'|'.join(GRIPPER_POSES)}]")
        joints, target = GRIPPER_JOINTS, GRIPPER_POSES[args[1]]
    elif args[0] == "custom":
        target = [float(a) for a in args[1:]]
        if len(target) != 6:
            sys.exit("custom needs exactly 6 angles (radians)")
    elif args[0] in POSES:
        target = POSES[args[0]]
    else:
        sys.exit(f"unknown pose '{args[0]}'")

    rclpy.init()
    node = Mover()
    start = time.monotonic()
    while node.pub.get_subscription_count() == 0 or not node.state:
        rclpy.spin_once(node, timeout_sec=0.1)
        if time.monotonic() - start > TIMEOUT:
            print("FAILED: no controller or joint states found. Is Webots playing?")
            sys.exit(1)

    msg = JointTrajectory()
    msg.joint_names = joints
    point = JointTrajectoryPoint()
    point.positions = target
    point.time_from_start.sec = MOVE_SECONDS
    msg.points = [point]
    node.pub.publish(msg)
    print(f"sent target {target}")

    start = time.monotonic()
    while time.monotonic() - start < TIMEOUT:
        rclpy.spin_once(node, timeout_sec=0.1)
        err = node.error(joints, target)
        if err is not None and err < TOLERANCE and time.monotonic() - start > 1.0:
            print(f"REACHED in {time.monotonic() - start:.1f} s (max error {err:.4f} rad)")
            break
    else:
        print(f"NOT REACHED (max error {node.error(joints, target)} rad)")
        rclpy.shutdown()
        sys.exit(1)
    rclpy.shutdown()


if __name__ == "__main__":
    main()
