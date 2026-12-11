#!/usr/bin/env python3
"""Ask MoveIt to plan (and execute) a collision-aware move to a set of joint angles.

usage: moveit_goto.py shelf|back|custom <6 angles> [--plan-only]
  shelf  arm straight up, base facing the shelf     back  arm straight up, base facing away
"""
import sys

import rclpy
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint
from rclpy.action import ActionClient
from rclpy.node import Node

JOINTS = ['shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
          'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint']
POSES = {
    'shelf': [3.14159, -1.5708, 0.0, 0.0, 0.0, 0.0],
    'back': [0.0, -1.5708, 0.0, 0.0, 0.0, 0.0],
}
ERRORS = {1: 'SUCCESS', -1: 'PLANNING_FAILED', -2: 'INVALID_MOTION_PLAN', -4: 'CONTROL_FAILED',
          -5: 'UNABLE_TO_AQUIRE_SENSOR_DATA', -6: 'TIMED_OUT', -7: 'PREEMPTED',
          -10: 'START_STATE_IN_COLLISION', -12: 'GOAL_IN_COLLISION',
          -11: 'START_STATE_VIOLATES_PATH_CONSTRAINTS', -13: 'GOAL_VIOLATES_PATH_CONSTRAINTS',
          -14: 'GOAL_CONSTRAINTS_VIOLATED', -15: 'INVALID_GROUP_NAME', -16: 'INVALID_GOAL_CONSTRAINTS'}


def main():
    args = [a for a in sys.argv[1:] if a != '--plan-only']
    plan_only = '--plan-only' in sys.argv
    if not args:
        print(__doc__)
        return 2
    if args[0] == 'custom' and len(args) == 7:
        target = [float(a) for a in args[1:]]
    elif args[0] in POSES:
        target = POSES[args[0]]
    else:
        print(__doc__)
        return 2

    rclpy.init()
    node = Node('moveit_goto')
    client = ActionClient(node, MoveGroup, '/move_action')
    if not client.wait_for_server(timeout_sec=15):
        print('FAILED: /move_action not available (is mediguard_moveit_launch.py running?)')
        return 1

    goal = MoveGroup.Goal()
    req = goal.request
    req.group_name = 'ur5e_arm'
    req.num_planning_attempts = 5
    req.allowed_planning_time = 5.0
    req.max_velocity_scaling_factor = 0.3
    req.max_acceleration_scaling_factor = 0.3
    constraints = Constraints()
    for name, value in zip(JOINTS, target):
        constraints.joint_constraints.append(JointConstraint(
            joint_name=name, position=float(value),
            tolerance_above=0.005, tolerance_below=0.005, weight=1.0))
    req.goal_constraints = [constraints]
    goal.planning_options.plan_only = plan_only

    print(('planning' if plan_only else 'planning + executing'), 'to', [round(v, 3) for v in target])
    send = client.send_goal_async(goal)
    rclpy.spin_until_future_complete(node, send)
    handle = send.result()
    if not handle.accepted:
        print('FAILED: goal rejected')
        return 1
    done = handle.get_result_async()
    rclpy.spin_until_future_complete(node, done)
    code = done.result().result.error_code.val
    print(ERRORS.get(code, f'code {code}'))
    node.destroy_node()
    rclpy.shutdown()
    return 0 if code == 1 else 1


if __name__ == '__main__':
    raise SystemExit(main())
