#!/usr/bin/env python3
"""Can MoveIt plan a collision-free path to each of the 12 shelf slots? (plan only, no motion)"""
import csv
import os
import time

import rclpy
from geometry_msgs.msg import Pose
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (CollisionObject, Constraints, OrientationConstraint,
                             PositionConstraint)
from rclpy.action import ActionClient
from rclpy.node import Node
from shape_msgs.msg import SolidPrimitive

from setup_scene import BOARD_TOPS, BOX, SHELF_X, SLOT_Y, make, world_to_base

SLOTS = [int(v) for v in os.environ.get('SLOTS', '0,1,2,3,4,5,6,7,8,9,10,11').split(',')]
TCP_LEN = 0.22          # flange to fingertip (m), estimated from gripper_probe.py
PRE_DISTANCE = 0.10     # pre-grasp: fingertips this far in front of the box face
Z_OFFSET = float(os.environ.get('ZOFF', '0.015'))
TOL = float(os.environ.get('TOL', '0.1'))         # grip slightly above box centre so the lower fingers clear the board
QUAT = (-0.5, -0.5, 0.5, 0.5)   # tool z axis points into the shelf, tool x axis sideways (pinch across the box width)
ERRORS = {1: 'ok', -2: 'invalid plan', -1: 'planning failed', -6: 'timed out', -10: 'start in collision',
          -12: 'goal in collision', -31: 'no IK solution', -14: 'constraints violated'}


def goal_for(tool0_xyz):
    pc = PositionConstraint()
    pc.header.frame_id = 'base_link'
    pc.link_name = 'tool0'
    sphere = SolidPrimitive()
    sphere.type = SolidPrimitive.SPHERE
    sphere.dimensions = [0.01]
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = tool0_xyz
    pose.orientation.w = 1.0
    pc.constraint_region.primitives = [sphere]
    pc.constraint_region.primitive_poses = [pose]
    pc.weight = 1.0
    oc = OrientationConstraint()
    oc.header.frame_id = 'base_link'
    oc.link_name = 'tool0'
    oc.orientation.x, oc.orientation.y, oc.orientation.z, oc.orientation.w = QUAT
    oc.absolute_x_axis_tolerance = oc.absolute_y_axis_tolerance = oc.absolute_z_axis_tolerance = TOL
    oc.weight = 1.0
    c = Constraints()
    c.position_constraints = [pc]
    c.orientation_constraints = [oc]
    goal = MoveGroup.Goal()
    goal.request.group_name = 'ur5e_arm'
    goal.request.num_planning_attempts = 3
    goal.request.allowed_planning_time = 3.0
    goal.request.goal_constraints = [c]
    goal.planning_options.plan_only = os.environ.get('EXEC') != '1'
    return goal


def plan_once(node, client, tool0_xyz):
    send = client.send_goal_async(goal_for(tool0_xyz))
    rclpy.spin_until_future_complete(node, send)
    done = send.result().get_result_async()
    rclpy.spin_until_future_complete(node, done)
    code = done.result().result.error_code.val
    return ERRORS.get(code, f'code {code}')


def plan(node, client, tool0_xyz, tries=3):
    for attempt in range(1, tries + 1):
        result = plan_once(node, client, tool0_xyz)
        if result != 'invalid plan':
            break
    return f'ok (try {attempt})' if result == 'ok' and attempt > 1 else result


def main():
    rclpy.init()
    node = Node('reach_test')
    client = ActionClient(node, MoveGroup, '/move_action')
    pub = node.create_publisher(CollisionObject, '/collision_object', 10)
    if not client.wait_for_server(timeout_sec=15):
        print('FAILED: /move_action not available')
        return 1
    rows = []
    for i in SLOTS:
        tier, pos = i // 4, i % 4
        name = 'BOX_%02d' % (i + 1)
        centre_world = (SHELF_X, SLOT_Y[pos], BOARD_TOPS[tier] + BOX[2] / 2 + 0.001)
        bx, by, bz = world_to_base(*centre_world)
        front_x = bx + BOX[0] / 2                       # box face that faces the robot
        pre = plan(node, client, (front_x + PRE_DISTANCE + TCP_LEN, by, bz + Z_OFFSET))
        remove = CollisionObject()
        remove.header.frame_id = 'base_link'
        remove.id = name
        remove.operation = CollisionObject.REMOVE
        pub.publish(remove)
        time.sleep(0.6)
        grasp = plan(node, client, (bx + TCP_LEN, by, bz + Z_OFFSET))
        pub.publish(make(name, centre_world, BOX))      # put the box back
        time.sleep(0.6)
        rows.append((name, tier + 1, pos + 1, pre, grasp))
        print(f'{name}  tier {tier + 1} pos {pos + 1}   pre-grasp: {pre:18s} grasp: {grasp}')
    ok_pre = sum(r[3].startswith('ok') for r in rows)
    ok_grasp = sum(r[4].startswith('ok') for r in rows)
    print(f'\nreachable: pre-grasp {ok_pre}/12, grasp depth {ok_grasp}/12')
    path = os.path.expanduser('~/mediguard_ws/reach_results.csv')
    with open(path, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['box', 'tier', 'pos', 'pre_grasp', 'grasp'])
        w.writerows(rows)
    print('saved', path)
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
