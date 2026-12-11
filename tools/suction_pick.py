#!/usr/bin/env python3
"""MediGuard suction pick-and-place on the UR5e.

  python3 suction_pick.py reach        plan-only check of all 12 slots (pre-grasp + straight push), no motion
  python3 suction_pick.py pick 2       full cycle for BOX_02: approach, push, suck, lift, retreat, carry, drop in chute

Needs: ros2 launch mediguard_simulation mediguard_moveit_launch.py   and   python3 setup_scene.py
"""
import csv
import math
import os
import sys
import time

import rclpy
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Pose, PoseStamped
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import AttachedCollisionObject, CollisionObject, Constraints, JointConstraint
from moveit_msgs.srv import GetCartesianPath, GetPositionIK
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from setup_scene import BOARD_TOPS, BOX, SHELF_X, SLOT_Y, make, world_to_base

JOINTS = ['shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
          'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint']
SEED = {'shoulder_pan_joint': 0.1276, 'shoulder_lift_joint': -1.6155, 'elbow_joint': -2.6686,
        'wrist_1_joint': -1.8993, 'wrist_2_joint': -1.3747, 'wrist_3_joint': 3.0495}
READY = [0.0, -1.57, 1.57, -1.57, -1.57, 0.0]

TCP_LEN = 0.10                          # flange to suction-cup tip (m)
PRE_DISTANCE = 0.10                     # pre-grasp: cup tip this far in front of the box face
LIFT = 0.02                             # lift the box off the board before retreating
QUAT = (-0.5, -0.5, 0.5, 0.5)           # tool z into the shelf, tool y down
QUAT_DOWN = (1.0, 0.0, 0.0, 0.0)        # tool z pointing straight down (over the chute)
CHUTE_WORLD = (0.25, -0.62)             # centre of the dispensing chute in the Webots world
CHUTE_FLOOR_TOP = 0.64
DROP_CLEARANCE = 0.15                   # height of the box bottom above the chute floor when released
STEP = 0.005                            # metres between points of a straight path
SPEED = 0.05                            # metres per second along straight paths
TOPIC = '/ur5e/ur_joint_trajectory_controller/joint_trajectory'
ERRORS = {1: 'ok', -1: 'planning failed', -2: 'invalid plan', -10: 'start in collision',
          -12: 'goal in collision', -31: 'no IK solution', 99999: 'no valid goal state'}


# ---------------------------------------------------------------- pure helpers (unit-tested)
def unwrap(angle, seed):
    """Equivalent angle within +-pi of the seed (removes extra full turns)."""
    return seed + ((angle - seed + math.pi) % (2 * math.pi) - math.pi)


def slot_geometry(i):
    """Slot index 0..11 -> (name, tier, pos, box centre in the Webots world, box centre in base_link)."""
    tier, pos = i // 4, i % 4
    centre_world = (SHELF_X, SLOT_Y[pos], BOARD_TOPS[tier] + BOX[2] / 2 + 0.001)
    return 'BOX_%02d' % (i + 1), tier, pos, centre_world, world_to_base(*centre_world)


def tool_targets(base_centre):
    """tool0 positions (base_link) for pre-grasp, touch (tip on the box front face) and lifted retreat."""
    bx, by, bz = base_centre
    front_x = bx + BOX[0] / 2
    pre = (front_x + PRE_DISTANCE + TCP_LEN, by, bz)
    touch = (front_x + TCP_LEN, by, bz)
    return pre, touch


def chute_tool_target():
    """tool0 position over the chute with the cup pointing down; the box hangs BOX[0] below the tip."""
    x, y, _ = world_to_base(CHUTE_WORLD[0], CHUTE_WORLD[1], 0.0)
    world_z = CHUTE_FLOOR_TOP + DROP_CLEARANCE + BOX[0] + TCP_LEN
    return (x, y, world_z - 0.62)


def retime(names, positions, step_time, first=0.6):
    """Joint positions along a path -> JointTrajectory points with finite-difference velocities."""
    n = len(positions)
    pts = []
    for k, pos in enumerate(positions):
        t = first + k * step_time
        if 0 < k < n - 1:
            vel = [(positions[k + 1][j] - positions[k - 1][j]) / (2 * step_time) for j in range(len(pos))]
        else:
            vel = [0.0] * len(pos)
        pts.append((t, list(pos), vel))
    return pts


# ---------------------------------------------------------------- ROS node
class Picker(Node):
    def __init__(self):
        super().__init__('suction_pick')
        self.joints = {}
        self.status = []
        self.create_subscription(JointState, '/ur5e/joint_states', self._on_joints, 10)
        self.create_subscription(String, '/suction/status', lambda m: self.status.append(m.data), 10)
        self.traj_pub = self.create_publisher(JointTrajectory, TOPIC, 10)
        self.scene_pub = self.create_publisher(CollisionObject, '/collision_object', 10)
        self.attach_pub = self.create_publisher(AttachedCollisionObject, '/attached_collision_object', 10)
        self.cmd_pub = self.create_publisher(String, '/suction/command', 10)
        self.move = ActionClient(self, MoveGroup, '/move_action')
        self.ik = self.create_client(GetPositionIK, '/compute_ik')
        self.cart = self.create_client(GetCartesianPath, '/compute_cartesian_path')

    def _on_joints(self, msg):
        self.joints = dict(zip(msg.name, msg.position))

    def wait_ready(self):
        ok = (self.move.wait_for_server(timeout_sec=20) and self.ik.wait_for_service(timeout_sec=20)
              and self.cart.wait_for_service(timeout_sec=20))
        t0 = time.time()
        while len([j for j in JOINTS if j in self.joints]) < 6 and time.time() - t0 < 10:
            rclpy.spin_once(self, timeout_sec=0.1)
        return ok and len(self.joints) >= 6

    def pause(self, seconds):
        t0 = time.time()
        while time.time() - t0 < seconds:
            rclpy.spin_once(self, timeout_sec=0.05)

    def current(self):
        return {j: self.joints[j] for j in JOINTS}

    # --- MoveIt calls
    def solve_ik(self, xyz, quat, seed):
        req = GetPositionIK.Request()
        r = req.ik_request
        r.group_name = 'ur5e_arm'
        r.ik_link_name = 'tool0'
        r.avoid_collisions = True
        r.timeout.sec = 1
        r.robot_state.is_diff = True
        r.robot_state.joint_state.name = JOINTS
        r.robot_state.joint_state.position = [float(seed[n]) for n in JOINTS]
        ps = PoseStamped()
        ps.header.frame_id = 'base_link'
        ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = xyz
        (ps.pose.orientation.x, ps.pose.orientation.y,
         ps.pose.orientation.z, ps.pose.orientation.w) = quat
        r.pose_stamped = ps
        future = self.ik.call_async(req)
        rclpy.spin_until_future_complete(self, future)
        res = future.result()
        if res.error_code.val != 1:
            return None
        js = res.solution.joint_state
        raw = {n: p for n, p in zip(js.name, js.position) if n in JOINTS}
        return {n: unwrap(raw[n], seed[n]) for n in JOINTS}

    def plan_joints(self, target, execute, start=None, tries=4):
        code = None
        for attempt in range(1, tries + 1):
            goal = MoveGroup.Goal()
            req = goal.request
            req.group_name = 'ur5e_arm'
            req.num_planning_attempts = 3
            req.allowed_planning_time = 4.0
            if start is not None:
                req.start_state.is_diff = True
                req.start_state.joint_state.name = JOINTS
                req.start_state.joint_state.position = [float(start[n]) for n in JOINTS]
            c = Constraints()
            for n in JOINTS:
                c.joint_constraints.append(JointConstraint(
                    joint_name=n, position=float(target[n]),
                    tolerance_above=0.01, tolerance_below=0.01, weight=1.0))
            req.goal_constraints = [c]
            goal.planning_options.plan_only = not execute
            send = self.move.send_goal_async(goal)
            rclpy.spin_until_future_complete(self, send)
            done = send.result().get_result_async()
            rclpy.spin_until_future_complete(self, done)
            code = done.result().result.error_code.val
            if code == 1:
                return True, attempt
            if code not in (-2, -1, 99999):
                break
        return False, ERRORS.get(code, 'code %s' % code)

    def straight(self, start, xyz_list, quat):
        """Cartesian path through xyz_list from the joint state `start`. Returns (fraction, joint positions)."""
        req = GetCartesianPath.Request()
        req.header.frame_id = 'base_link'
        req.start_state.is_diff = True
        req.start_state.joint_state.name = JOINTS
        req.start_state.joint_state.position = [float(start[n]) for n in JOINTS]
        req.group_name = 'ur5e_arm'
        req.link_name = 'tool0'
        for xyz in xyz_list:
            p = Pose()
            p.position.x, p.position.y, p.position.z = xyz
            p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = quat
            req.waypoints.append(p)
        req.max_step = STEP
        req.jump_threshold = 0.0
        req.avoid_collisions = True
        future = self.cart.call_async(req)
        rclpy.spin_until_future_complete(self, future)
        res = future.result()
        jt = res.solution.joint_trajectory
        order = [jt.joint_names.index(n) for n in JOINTS]
        positions = [[pt.positions[i] for i in order] for pt in jt.points]
        return res.fraction, positions

    def follow(self, positions, timeout=40.0):
        """Send a joint path to the controller at SPEED and wait until it has arrived."""
        pts = retime(JOINTS, positions, STEP / SPEED)
        msg = JointTrajectory()
        msg.joint_names = JOINTS
        for t, pos, vel in pts:
            point = JointTrajectoryPoint()
            point.positions, point.velocities = pos, vel
            point.time_from_start = Duration(sec=int(t), nanosec=int((t % 1) * 1e9))
            msg.points.append(point)
        self.traj_pub.publish(msg)
        final = positions[-1]
        t0 = time.time()
        while time.time() - t0 < timeout:
            rclpy.spin_once(self, timeout_sec=0.05)
            err = max(abs(self.joints[j] - final[k]) for k, j in enumerate(JOINTS))
            if err < 0.02 and time.time() - t0 > pts[-1][0] * 0.9:
                return True
        return False

    # --- scene and suction
    def scene_remove(self, name):
        o = CollisionObject()
        o.header.frame_id = 'base_link'
        o.id = name
        o.operation = CollisionObject.REMOVE
        self.scene_pub.publish(o)
        self.pause(0.6)

    def scene_add(self, name, centre_world):
        self.scene_pub.publish(make(name, centre_world, BOX))
        self.pause(0.6)

    def attach_in_scene(self, name):
        o = CollisionObject()
        o.header.frame_id = 'tool0'
        o.id = name
        o.operation = CollisionObject.ADD
        prim = SolidPrimitive()
        prim.type = SolidPrimitive.BOX
        prim.dimensions = [BOX[1], BOX[2], BOX[0]]          # tool x = box width, tool y = height, tool z = depth
        pose = Pose()
        pose.position.z = TCP_LEN + BOX[0] / 2
        pose.orientation.w = 1.0
        o.primitives, o.primitive_poses = [prim], [pose]
        a = AttachedCollisionObject()
        a.link_name = 'tool0'
        a.object = o
        a.touch_links = ['tool0', 'flange', 'wrist_3_link', 'wrist_2_link', 'suction_cup']
        self.attach_pub.publish(a)
        self.pause(0.6)

    def detach_in_scene(self, name):
        o = CollisionObject()
        o.id = name
        o.operation = CollisionObject.REMOVE
        a = AttachedCollisionObject()
        a.link_name = 'tool0'
        a.object = o
        self.attach_pub.publish(a)
        self.pause(0.6)

    def suction(self, command, expect, timeout=4.0):
        self.status.clear()
        self.cmd_pub.publish(String(data=command))
        t0 = time.time()
        while time.time() - t0 < timeout:
            rclpy.spin_once(self, timeout_sec=0.05)
            for s in self.status:
                if s.startswith(expect) or s.startswith('REFUSED') or s.startswith('ERR'):
                    return s
        return 'TIMEOUT (is suction_supervisor running?)'

    def box_position(self, name):
        reply = self.suction('where ' + name, 'OK ')
        try:
            return [float(v) for v in reply.split(' at ')[1].split()]
        except Exception:
            return None


# ---------------------------------------------------------------- the two modes
def chain_solutions(node, upto):
    """Pre-grasp IK for slots 0..upto, each seeded from its left / lower neighbour (keeps one posture family)."""
    solved, out = {}, {}
    for i in range(upto + 1):
        name, tier, pos, _, base_centre = slot_geometry(i)
        pre, _ = tool_targets(base_centre)
        seed = solved.get((tier, pos - 1)) or solved.get((tier - 1, pos)) or SEED
        sol = node.solve_ik(pre, QUAT, seed)
        if sol:
            solved[(tier, pos)] = sol
        out[i] = sol
    return out


def reach(node):
    sols = chain_solutions(node, 11)
    rows, good = [], 0
    for i in range(12):
        name, tier, pos, centre_world, base_centre = slot_geometry(i)
        pre, touch = tool_targets(base_centre)
        sol = sols[i]
        status, fraction = 'no IK', ''
        if sol:
            ok, info = node.plan_joints(sol, execute=False, start=SEED)
            status = 'ok' if ok else info
            if ok:
                node.scene_remove(name)
                fraction, _ = node.straight(sol, [touch], QUAT)
                node.scene_add(name, centre_world)
                fraction = round(fraction, 3)
        chute = node.solve_ik(chute_tool_target(), QUAT_DOWN, sol or SEED)
        rows.append((name, tier + 1, pos + 1, status, fraction, 'yes' if chute else 'no'))
        good += status == 'ok' and fraction != '' and fraction >= 0.999 and chute is not None
        print(f'{name}  tier {tier + 1} pos {pos + 1}   pre-grasp: {status:18s} straight push to the face: '
              f'{fraction}   chute pose IK: {"yes" if chute else "no"}')
    print(f'\nreachable end to end: {good}/12')
    path = os.path.expanduser('~/mediguard_ws/reach_suction_results.csv')
    with open(path, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['box', 'tier', 'pos', 'pre_grasp', 'push_fraction', 'chute_ik'])
        w.writerows(rows)
    print('saved', path)
    return 0


def pick(node, slot):
    t_start = time.time()
    name, tier, pos, centre_world, base_centre = slot_geometry(slot)
    pre, touch = tool_targets(base_centre)
    print(f'picking {name} (tier {tier + 1}, position {pos + 1})')

    print('1/8 solve the approach posture')
    sol = chain_solutions(node, slot)[slot]
    if not sol:
        print('FAILED: no IK solution for the pre-grasp')
        return 1

    print('2/8 move to the pre-grasp (collision-checked plan)')
    ok, info = node.plan_joints(sol, execute=True)
    if not ok:
        print('FAILED: could not reach the pre-grasp:', info)
        return 1

    print('3/8 straight push until the cup touches the box face')
    node.scene_remove(name)
    frac, path = node.straight(node.current(), [touch], QUAT)
    if frac < 0.999 or not node.follow(path):
        print('FAILED: straight push', round(frac, 3))
        node.scene_add(name, centre_world)
        return 1

    print('4/8 suction on')
    reply = node.suction('attach ' + name, 'ATTACHED')
    print('   ', reply)
    if not reply.startswith('ATTACHED'):
        node.scene_add(name, centre_world)
        return 1
    node.attach_in_scene(name)

    print('5/8 lift a little, then straight retreat')
    start = node.current()
    lift = (touch[0], touch[1], touch[2] + LIFT)
    back = (pre[0], pre[1], pre[2] + LIFT)
    frac, path = node.straight(start, [lift, back], QUAT)
    if frac < 0.999 or not node.follow(path):
        print('FAILED: retreat', round(frac, 3))
        return 1

    print('6/8 carry to the dispensing chute')
    over = node.solve_ik(chute_tool_target(), QUAT_DOWN, node.current())
    if not over:
        print('FAILED: no IK solution over the chute')
        return 1
    ok, info = node.plan_joints(over, execute=True)
    if not ok:
        print('FAILED: carry plan:', info)
        return 1

    print('7/8 suction off, drop into the chute')
    print('   ', node.suction('release', 'RELEASED'))
    node.detach_in_scene(name)
    node.pause(2.0)                                      # let the box fall
    p = node.box_position(name)
    inside = (p is not None and abs(p[0] - CHUTE_WORLD[0]) < 0.11 and abs(p[1] - CHUTE_WORLD[1]) < 0.11
              and p[2] < CHUTE_FLOOR_TOP + 0.12)

    print('8/8 return to the ready pose')
    node.plan_joints(dict(zip(JOINTS, READY)), execute=True)

    cycle = time.time() - t_start
    print(f'\n{name}: box position in world {p}  ->  {"IN THE CHUTE" if inside else "NOT in the chute"}')
    print(f'cycle time {cycle:.1f} s')
    return 0 if inside else 1


def main():
    mode = sys.argv[1] if len(sys.argv) > 1 else ''
    rclpy.init()
    node = Picker()
    if not node.wait_ready():
        print('FAILED: MoveIt or joint states not available (is the launch running?)')
        return 1
    if mode == 'reach':
        code = reach(node)
    elif mode == 'pick' and len(sys.argv) > 2:
        code = pick(node, int(sys.argv[2]) - 1)
    else:
        print(__doc__)
        code = 2
    node.destroy_node()
    rclpy.shutdown()
    return code


if __name__ == '__main__':
    raise SystemExit(main())
