#!/usr/bin/env python3
"""One real pick attempt: open -> pre-grasp -> straight push -> close -> straight retreat.
usage: pick_one.py [slot 0..11]     (default 1 = BOX_02)"""
import os
import subprocess
import sys
import time

import rclpy
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Pose
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import CollisionObject, Constraints, JointConstraint
from moveit_msgs.srv import GetCartesianPath, GetPositionIK
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from reach_seeded import JOINTS, SEED, solve_ik
from reach_test import (BOARD_TOPS, BOX, PRE_DISTANCE, QUAT, SHELF_X, SLOT_Y, TCP_LEN, Z_OFFSET,
                        world_to_base)

TOPIC = '/ur5e/ur_joint_trajectory_controller/joint_trajectory'
MOVE_ARM = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'move_arm.py')
STEP = 0.005          # metres between path points
SPEED = 0.04          # metres per second along the push / retreat


def gripper(which):
    subprocess.run(['python3', MOVE_ARM, 'gripper', which], check=False)


class Picker(Node):
    def __init__(self):
        super().__init__('pick_one')
        self.q = {}
        self.create_subscription(JointState, '/ur5e/joint_states', self.on_js, 10)
        self.pub = self.create_publisher(JointTrajectory, TOPIC, 10)
        self.scene = self.create_publisher(CollisionObject, '/collision_object', 10)
        self.ik = self.create_client(GetPositionIK, '/compute_ik')
        self.cart = self.create_client(GetCartesianPath, '/compute_cartesian_path')
        self.move = ActionClient(self, MoveGroup, '/move_action')

    def on_js(self, msg):
        for n, p in zip(msg.name, msg.position):
            self.q[n] = p

    def spin_for(self, sec):
        t0 = time.time()
        while time.time() - t0 < sec:
            rclpy.spin_once(self, timeout_sec=0.05)

    def reached(self, target, tol=0.03, timeout=15.0):
        t0 = time.time()
        while time.time() - t0 < timeout:
            rclpy.spin_once(self, timeout_sec=0.1)
            if all(n in self.q and abs(self.q[n] - target[n]) < tol for n in target):
                return True
        return False

    def move_to(self, target, tries=3):
        """Plan (collision-aware) and execute a move to these joint angles."""
        for _ in range(tries):
            goal = MoveGroup.Goal()
            req = goal.request
            req.group_name = 'ur5e_arm'
            req.num_planning_attempts = 3
            req.allowed_planning_time = 3.0
            req.max_velocity_scaling_factor = 0.3
            req.max_acceleration_scaling_factor = 0.3
            c = Constraints()
            for name in JOINTS:
                c.joint_constraints.append(JointConstraint(
                    joint_name=name, position=float(target[name]),
                    tolerance_above=0.01, tolerance_below=0.01, weight=1.0))
            req.goal_constraints = [c]
            goal.planning_options.plan_only = False
            send = self.move.send_goal_async(goal)
            rclpy.spin_until_future_complete(self, send)
            done = send.result().get_result_async()
            rclpy.spin_until_future_complete(self, done)
            code = done.result().result.error_code.val
            if code == 1:
                return True
            print('   planner said', code, '- retrying' if code in (-2, -1, 99999) else '')
            if code not in (-2, -1, 99999):
                break
        return False

    def remove_box(self, name):
        msg = CollisionObject()
        msg.header.frame_id = 'base_link'
        msg.id = name
        msg.operation = CollisionObject.REMOVE
        self.scene.publish(msg)
        self.spin_for(0.8)

    def follow_line(self, xyz):
        """Straight-line move of tool0 from where the arm is now to xyz (collision-checked)."""
        req = GetCartesianPath.Request()
        req.header.frame_id = 'base_link'
        req.start_state.is_diff = True
        req.group_name = 'ur5e_arm'
        req.link_name = 'tool0'
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = xyz
        pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = QUAT
        req.waypoints = [pose]
        req.max_step = STEP
        req.jump_threshold = 0.0
        req.avoid_collisions = True
        future = self.cart.call_async(req)
        rclpy.spin_until_future_complete(self, future)
        res = future.result()
        if res.fraction < 0.999:
            print(f'   straight line only {res.fraction:.2f} collision-free - not executing')
            return False
        jt = res.solution.joint_trajectory
        dt = STEP / SPEED
        traj = JointTrajectory()
        traj.joint_names = list(jt.joint_names)
        pts = [list(p.positions) for p in jt.points]
        for i, q in enumerate(pts):
            prev, nxt = pts[max(i - 1, 0)], pts[min(i + 1, len(pts) - 1)]
            span = dt * (min(i + 1, len(pts) - 1) - max(i - 1, 0))
            vel = [(b - a) / span if span > 0 and 0 < i < len(pts) - 1 else 0.0
                   for a, b in zip(prev, nxt)]
            point = JointTrajectoryPoint()
            point.positions = q
            point.velocities = vel
            t = (i + 1) * dt
            point.time_from_start = Duration(sec=int(t), nanosec=int((t % 1) * 1e9))
            traj.points.append(point)
        self.pub.publish(traj)
        final = dict(zip(traj.joint_names, pts[-1]))
        return self.reached(final, tol=0.03, timeout=len(pts) * dt + 8)


def main():
    slot = int(sys.argv[1]) if len(sys.argv) > 1 else 1
    rclpy.init()
    n = Picker()
    if not (n.move.wait_for_server(timeout_sec=15) and n.ik.wait_for_service(timeout_sec=15)
            and n.cart.wait_for_service(timeout_sec=15)):
        print('FAILED: MoveIt services not available')
        return 1
    n.spin_for(1.5)
    tier, pos = slot // 4, slot % 4
    name = 'BOX_%02d' % (slot + 1)
    centre_world = (SHELF_X, SLOT_Y[pos], BOARD_TOPS[tier] + BOX[2] / 2 + 0.001)
    bx, by, bz = world_to_base(*centre_world)
    pre_xyz = (bx + BOX[0] / 2 + PRE_DISTANCE + TCP_LEN, by, bz + Z_OFFSET)
    grasp_xyz = (bx + TCP_LEN, by, bz + Z_OFFSET)

    print(f'picking {name} (tier {tier + 1}, position {pos + 1})')
    print('1/6 open gripper')
    gripper('open')
    print('2/6 move to pre-grasp')
    sol = solve_ik(n, n.ik, pre_xyz, SEED)
    if not sol or not n.move_to(sol):
        print('FAILED: could not reach the pre-grasp')
        return 1
    n.remove_box(name)       # the gripper is about to surround the box
    print('3/6 straight push into the shelf')
    if not n.follow_line(grasp_xyz):
        print('FAILED: push did not complete')
        return 1
    print('4/6 close gripper')
    gripper(os.environ.get('GRIP', 'grip'))
    n.spin_for(1.0)
    print('5/6 straight retreat')
    ok = n.follow_line(pre_xyz)
    print('6/6 finished (retreat ok: %s). Look at Webots: is the box still in the gripper?' % ok)
    n.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
