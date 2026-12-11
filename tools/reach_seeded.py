#!/usr/bin/env python3
"""Per slot: IK from a fixed seed posture -> plan to those exact angles -> straight push."""
import csv
import math
import os
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import CollisionObject, Constraints, JointConstraint
from moveit_msgs.srv import GetCartesianPath, GetPositionIK
from rclpy.action import ActionClient
from rclpy.node import Node

from reach_cartesian import straight_push
from reach_test import (BOARD_TOPS, BOX, ERRORS, PRE_DISTANCE, QUAT, SHELF_X, SLOT_Y, SLOTS,
                        TCP_LEN, Z_OFFSET, make, world_to_base)

JOINTS = ['shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
          'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint']
# Seed: the posture that worked in the screenshot, with the extra full turns removed.
SEED = {'shoulder_pan_joint': 0.1276, 'shoulder_lift_joint': -1.6155, 'elbow_joint': -2.6686,
        'wrist_1_joint': -1.8993, 'wrist_2_joint': -1.3747, 'wrist_3_joint': 3.0495}


def solve_ik(node, ik, xyz, seed):
    req = GetPositionIK.Request()
    r = req.ik_request
    r.group_name = 'ur5e_arm'
    r.ik_link_name = 'tool0'
    r.avoid_collisions = True
    r.timeout.sec = 1
    r.robot_state.is_diff = True
    r.robot_state.joint_state.name = JOINTS
    r.robot_state.joint_state.position = [seed[n] for n in JOINTS]
    ps = PoseStamped()
    ps.header.frame_id = 'base_link'
    ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = xyz
    ps.pose.orientation.x, ps.pose.orientation.y, ps.pose.orientation.z, ps.pose.orientation.w = QUAT
    r.pose_stamped = ps
    future = ik.call_async(req)
    rclpy.spin_until_future_complete(node, future)
    res = future.result()
    if res.error_code.val != 1:
        return None
    js = res.solution.joint_state
    raw = {n: p for n, p in zip(js.name, js.position) if n in JOINTS}
    return {n: seed[n] + ((raw[n] - seed[n] + math.pi) % (2 * math.pi) - math.pi) for n in JOINTS}


def plan_joints(node, client, target, tries=3):
    for attempt in range(1, tries + 1):
        goal = MoveGroup.Goal()
        req = goal.request
        req.group_name = 'ur5e_arm'
        req.num_planning_attempts = 3
        req.allowed_planning_time = 3.0
        req.start_state.is_diff = True
        req.start_state.joint_state.name = JOINTS
        req.start_state.joint_state.position = [SEED[n] for n in JOINTS]
        c = Constraints()
        for n in JOINTS:
            c.joint_constraints.append(JointConstraint(
                joint_name=n, position=float(target[n]),
                tolerance_above=0.01, tolerance_below=0.01, weight=1.0))
        req.goal_constraints = [c]
        goal.planning_options.plan_only = True
        send = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(node, send)
        done = send.result().get_result_async()
        rclpy.spin_until_future_complete(node, done)
        code = done.result().result.error_code.val
        if code == 1:
            return 'ok', attempt
        if code not in (-2, -1, 99999):
            break
    return ERRORS.get(code, f'code {code}'), attempt


def main():
    rclpy.init()
    node = Node('reach_seeded')
    client = ActionClient(node, MoveGroup, '/move_action')
    ik = node.create_client(GetPositionIK, '/compute_ik')
    cart = node.create_client(GetCartesianPath, '/compute_cartesian_path')
    pub = node.create_publisher(CollisionObject, '/collision_object', 10)
    if not (client.wait_for_server(timeout_sec=15) and ik.wait_for_service(timeout_sec=15)
            and cart.wait_for_service(timeout_sec=15)):
        print('FAILED: MoveIt services not available')
        return 1
    rows = []
    solved = {}
    for i in SLOTS:
        tier, pos = i // 4, i % 4
        name = 'BOX_%02d' % (i + 1)
        centre_world = (SHELF_X, SLOT_Y[pos], BOARD_TOPS[tier] + BOX[2] / 2 + 0.001)
        bx, by, bz = world_to_base(*centre_world)
        front_x = bx + BOX[0] / 2
        pre_xyz = (front_x + PRE_DISTANCE + TCP_LEN, by, bz + Z_OFFSET)
        grasp_xyz = (bx + TCP_LEN, by, bz + Z_OFFSET)
        seed = solved.get((tier, pos - 1)) or solved.get((tier - 1, pos)) or SEED
        sol = solve_ik(node, ik, pre_xyz, seed)
        if sol:
            solved[(tier, pos)] = sol
        status, tries, fraction, joints = 'no IK', 0, '', []
        if sol:
            joints = [round(sol[n], 2) for n in JOINTS]
            status, tries = plan_joints(node, client, sol)
            if status == 'ok':
                remove = CollisionObject()
                remove.header.frame_id = 'base_link'
                remove.id = name
                remove.operation = CollisionObject.REMOVE
                pub.publish(remove)
                time.sleep(0.6)
                fraction = round(straight_push(node, cart, sol, grasp_xyz), 3)
                pub.publish(make(name, centre_world, BOX))
                time.sleep(0.6)
        rows.append((name, tier + 1, pos + 1, status, tries, fraction, joints))
        print(f'{name}  tier {tier + 1} pos {pos + 1}   pre-grasp: {status:14s} tries {tries}   '
              f'straight push: {fraction}   joints[pan,lift,elbow,w1,w2,w3] {joints}')
    ok = sum(r[3] == 'ok' for r in rows)
    good = sum(1 for r in rows if r[5] != '' and r[5] >= 0.999)
    print(f'\npre-grasp ok {ok}/{len(rows)}, full straight push {good}/{len(rows)}')
    path = os.path.expanduser('~/mediguard_ws/reach_seeded_results.csv')
    with open(path, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['box', 'tier', 'pos', 'pre_grasp', 'tries', 'push_fraction', 'joints'])
        w.writerows(rows)
    print('saved', path)
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
