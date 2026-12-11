#!/usr/bin/env python3
"""Tells MoveIt where the table, shelf, boxes and bin are, so plans avoid them.

Webots and MoveIt use different frames. Webots: world origin, arm base at (0, 0, 0.62) turned
by pi about z. MoveIt: origin at the arm base (frame 'base_link'). A Webots point (x, y, z)
therefore becomes (-x, -y, z - 0.62). Numbers below must match tools/make_world.py.
"""
import time

import rclpy
from geometry_msgs.msg import Pose
from moveit_msgs.msg import CollisionObject
from rclpy.node import Node
from shape_msgs.msg import SolidPrimitive

TABLE_TOP = 0.62
BOARD_TOPS = [0.70, 0.95, 1.20]
SHELF_X = 0.65
SLOT_Y = [-0.36, -0.12, 0.12, 0.36]
BOX = (0.06, 0.08, 0.09)
SAFETY_GAP = 0.01        # table modelled 1 cm lower so the arm base does not "touch" it


def world_to_base(x, y, z):
    return (-x, -y, z - TABLE_TOP)


def make(name, centre_world, size):
    obj = CollisionObject()
    obj.header.frame_id = 'base_link'
    obj.id = name
    prim = SolidPrimitive()
    prim.type = SolidPrimitive.BOX
    prim.dimensions = [float(s) for s in size]
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = world_to_base(*centre_world)
    pose.orientation.w = 1.0
    obj.primitives = [prim]
    obj.primitive_poses = [pose]
    obj.operation = CollisionObject.ADD
    return obj


def build():
    objs = [make('table', (0.35, 0.0, (TABLE_TOP - SAFETY_GAP) / 2), (1.1, 1.7, TABLE_TOP - SAFETY_GAP))]
    for sx in (SHELF_X - 0.13, SHELF_X + 0.13):
        for sy in (-0.55, 0.55):
            objs.append(make(f'post_{sx:.2f}_{sy:.2f}', (sx, sy, (TABLE_TOP + 1.25) / 2),
                             (0.03, 0.03, 1.25 - TABLE_TOP)))
    for t, top in enumerate(BOARD_TOPS, 1):
        objs.append(make(f'shelf_board_{t}', (SHELF_X, 0.0, top - 0.01), (0.25, 1.10, 0.02)))
    for i in range(12):
        tier, pos = i // 4, i % 4
        objs.append(make('BOX_%02d' % (i + 1),
                         (SHELF_X, SLOT_Y[pos], BOARD_TOPS[tier] + BOX[2] / 2 + 0.001), BOX))
    bx, by = 0.25, -0.62
    objs.append(make('chute_floor', (bx, by, TABLE_TOP + 0.01), (0.24, 0.24, 0.02)))
    for name, p, s in (('chute_w1', (bx + 0.12, by, TABLE_TOP + 0.07), (0.02, 0.24, 0.12)),
                       ('chute_w2', (bx - 0.12, by, TABLE_TOP + 0.07), (0.02, 0.24, 0.12)),
                       ('chute_w3', (bx, by + 0.12, TABLE_TOP + 0.07), (0.24, 0.02, 0.12)),
                       ('chute_w4', (bx, by - 0.12, TABLE_TOP + 0.07), (0.24, 0.02, 0.12))):
        objs.append(make(name, p, s))
    return objs


def main():
    rclpy.init()
    node = Node('mediguard_scene')
    pub = node.create_publisher(CollisionObject, '/collision_object', 10)
    t0 = time.time()
    while pub.get_subscription_count() == 0 and time.time() - t0 < 20:
        rclpy.spin_once(node, timeout_sec=0.2)
    if pub.get_subscription_count() == 0:
        print('FAILED: move_group is not listening on /collision_object (is the launch running?)')
        return 1
    objs = build()
    for obj in objs:
        obj.header.stamp = node.get_clock().now().to_msg()
        pub.publish(obj)
        rclpy.spin_once(node, timeout_sec=0.05)
    time.sleep(1.0)
    print(f'published {len(objs)} collision objects (table, shelf posts/boards, 12 boxes, bin)')
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
