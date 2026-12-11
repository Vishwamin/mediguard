#!/usr/bin/env python3
"""Per slot: plan to the pre-grasp (free space), then check a straight-line push into the shelf."""
import csv
import os
import time

import rclpy
from geometry_msgs.msg import Pose
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import CollisionObject
from moveit_msgs.srv import GetCartesianPath
from rclpy.action import ActionClient
from rclpy.node import Node

from reach_test import (BOARD_TOPS, BOX, ERRORS, PRE_DISTANCE, QUAT, SHELF_X, SLOT_Y, SLOTS,
                        TCP_LEN, Z_OFFSET, goal_for, make, world_to_base)


def plan_pre(node, client, xyz, tries=3):
    for attempt in range(1, tries + 1):
        send = client.send_goal_async(goal_for(xyz))
        rclpy.spin_until_future_complete(node, send)
        done = send.result().get_result_async()
        rclpy.spin_until_future_complete(node, done)
        res = done.result().result
        code = res.error_code.val
        if code == 1:
            jt = res.planned_trajectory.joint_trajectory
            return 'ok', attempt, dict(zip(jt.joint_names, jt.points[-1].positions))
        if code not in (-2, -1, 99999):
            break
    return ERRORS.get(code, f'code {code}'), attempt, None


def straight_push(node, cart, start_joints, xyz):
    req = GetCartesianPath.Request()
    req.header.frame_id = 'base_link'
    req.start_state.is_diff = True               # joints not listed (fingers) keep their current value
    req.start_state.joint_state.name = list(start_joints.keys())
    req.start_state.joint_state.position = list(start_joints.values())
    req.group_name = 'ur5e_arm'
    req.link_name = 'tool0'
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = xyz
    pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = QUAT
    req.waypoints = [pose]
    req.max_step = 0.005
    req.jump_threshold = 0.0
    req.avoid_collisions = True
    future = cart.call_async(req)
    rclpy.spin_until_future_complete(node, future)
    return future.result().fraction


def main():
    rclpy.init()
    node = Node('reach_cartesian')
    client = ActionClient(node, MoveGroup, '/move_action')
    cart = node.create_client(GetCartesianPath, '/compute_cartesian_path')
    pub = node.create_publisher(CollisionObject, '/collision_object', 10)
    if not client.wait_for_server(timeout_sec=15) or not cart.wait_for_service(timeout_sec=15):
        print('FAILED: MoveIt services not available')
        return 1
    rows = []
    for i in SLOTS:
        tier, pos = i // 4, i % 4
        name = 'BOX_%02d' % (i + 1)
        centre_world = (SHELF_X, SLOT_Y[pos], BOARD_TOPS[tier] + BOX[2] / 2 + 0.001)
        bx, by, bz = world_to_base(*centre_world)
        front_x = bx + BOX[0] / 2
        pre_xyz = (front_x + PRE_DISTANCE + TCP_LEN, by, bz + Z_OFFSET)
        grasp_xyz = (bx + TCP_LEN, by, bz + Z_OFFSET)
        status, tries, joints = plan_pre(node, client, pre_xyz)
        fraction = ''
        if joints:
            remove = CollisionObject()
            remove.header.frame_id = 'base_link'
            remove.id = name
            remove.operation = CollisionObject.REMOVE
            pub.publish(remove)
            time.sleep(0.6)
            fraction = round(straight_push(node, cart, joints, grasp_xyz), 3)
            pub.publish(make(name, centre_world, BOX))
            time.sleep(0.6)
        jr = [round(joints[n], 2) for n in sorted(joints)] if joints else []
        rows.append((name, tier + 1, pos + 1, status, tries, fraction))
        print(f'{name}  tier {tier + 1} pos {pos + 1}   pre-grasp: {status:18s} tries {tries}   straight push: {fraction}  joints[elbow,lift,pan,w1,w2,w3] {jr}')
    good = sum(1 for r in rows if r[5] != '' and r[5] >= 0.999)
    print(f'\npre-grasp ok {sum(r[3] == "ok" for r in rows)}/{len(rows)}, full straight push {good}/{len(rows)}')
    path = os.path.expanduser('~/mediguard_ws/reach_cartesian_results.csv')
    with open(path, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['box', 'tier', 'pos', 'pre_grasp', 'tries', 'push_fraction'])
        w.writerows(rows)
    print('saved', path)
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
