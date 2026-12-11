#!/usr/bin/env python3
"""Simulated vacuum gripper: a Webots supervisor that is also a ROS 2 node.

Commands (std_msgs/String on /suction/command), answers on /suction/status:
  attach BOX_02   if the suction cup is on the box's front face (within tolerance) the box
                  then follows the cup rigidly; otherwise the attach is refused
  release         drop the held box
  where BOX_02    report the box position in the Webots world
  dump            print the robot's node names to the Webots console (debugging)
"""
import os
import sys

WEBOTS_HOME = os.environ.get('WEBOTS_HOME', '/usr/local/webots')
sys.path.append(os.path.join(WEBOTS_HOME, 'lib', 'controller', 'python'))

import rclpy  # noqa: E402
from controller import Supervisor  # noqa: E402
from rclpy.node import Node  # noqa: E402
from std_msgs.msg import String  # noqa: E402

from mediguard_simulation.suction_math import (axis_angle, check_alignment, find_named,  # noqa: E402
                                               find_primitive_solid, list_names, mat_mul, mat_t, mat_t_vec, mat_vec)

CUP_LINK = 'suction_cup'
CUP_LEN = 0.10          # cup tip distance along the cup's local z (m)
BOX_DEPTH = 0.06        # box size along x (m); must match make_world.py
LATERAL_TOL = 0.02      # sideways / vertical error allowed at attach (m)
DEPTH_TOL = 0.02        # error along the push direction allowed at attach (m)
ANGLE_TOL = 0.2         # pointing error allowed at attach (rad, about 11 degrees)


class SuctionSupervisor:
    def __init__(self):
        self.sup = Supervisor()
        self.dt = int(self.sup.getBasicTimeStep())
        rclpy.init()
        self.ros = Node('suction_supervisor')
        self.queue = []
        self.ros.create_subscription(String, '/suction/command', lambda m: self.queue.append(m.data), 10)
        self.status = self.ros.create_publisher(String, '/suction/status', 10)
        self.cup = None
        self.box = None
        self.box_name = None
        self.rel_pos = None
        self.rel_R = None

    def say(self, text):
        print('[suction]', text, flush=True)
        self.status.publish(String(data=text))

    def find_cup(self):
        if self.cup is None:
            self.cup = find_named(self.sup.getRoot(), CUP_LINK)
            if self.cup is None:
                # the URDF importer names links solid0, solid1 ...: use the one drawn as a plain cylinder
                robot = find_named(self.sup.getRoot(), 'UR5e')
                if robot is not None:
                    self.cup = find_primitive_solid(robot)
            if self.cup is not None:
                name_field = self.cup.getField('name')
                label = name_field.getSFString() if name_field is not None else '?'
                self.say(f'OK suction cup found (Webots node {label})')
        return self.cup

    def handle(self, command):
        parts = command.split()
        if not parts:
            return
        if parts[0] == 'attach' and len(parts) == 2:
            self.attach(parts[1])
        elif parts[0] == 'release':
            self.release()
        elif parts[0] == 'where' and len(parts) == 2:
            node = self.sup.getFromDef(parts[1])
            if node is None:
                self.say(f'ERR no box named {parts[1]}')
            else:
                p = node.getPosition()
                self.say(f'OK {parts[1]} at {p[0]:.4f} {p[1]:.4f} {p[2]:.4f}')
        elif parts[0] == 'dump':
            for depth, kind, name in list_names(self.sup.getRoot()):
                if depth <= 30:
                    print('  ' * depth + f'{kind} {name}', flush=True)
            self.say('OK node tree printed in the Webots console')
        else:
            self.say(f'ERR unknown command: {command}')

    def attach(self, name):
        if self.box is not None:
            self.say(f'ERR already holding {self.box_name}')
            return
        cup = self.find_cup()
        if cup is None:
            self.say('ERR suction cup not found in the robot (run the dump command)')
            return
        box = self.sup.getFromDef(name)
        if box is None:
            self.say(f'ERR no box named {name}')
            return
        cup_pos, cup_R = cup.getPosition(), cup.getOrientation()
        box_pos, box_R = box.getPosition(), box.getOrientation()
        ok, lateral, depth, angle = check_alignment(cup_pos, cup_R, box_pos, BOX_DEPTH, CUP_LEN,
                                                    LATERAL_TOL, DEPTH_TOL, ANGLE_TOL)
        detail = f'lateral {lateral * 1000:.1f} mm, depth {depth * 1000:.1f} mm, angle {angle:.2f} rad'
        if not ok:
            self.say(f'REFUSED {name}: {detail}')
            return
        offset = [box_pos[i] - cup_pos[i] for i in range(3)]
        self.rel_pos = mat_t_vec(cup_R, offset)           # box position in the cup frame
        self.rel_R = mat_mul(mat_t(cup_R), box_R)          # box orientation in the cup frame
        self.box, self.box_name = box, name
        self.say(f'ATTACHED {name}: {detail}')

    def release(self):
        if self.box is None:
            self.say('OK nothing held')
            return
        name = self.box_name
        self.box.resetPhysics()
        self.box, self.box_name = None, None
        self.say(f'RELEASED {name}')

    def follow(self):
        cup_pos, cup_R = self.cup.getPosition(), self.cup.getOrientation()
        offset = mat_vec(cup_R, self.rel_pos)
        pos = [cup_pos[i] + offset[i] for i in range(3)]
        rot = axis_angle(mat_mul(cup_R, self.rel_R))
        self.box.getField('translation').setSFVec3f(pos)
        self.box.getField('rotation').setSFRotation(rot)
        self.box.resetPhysics()

    def run(self):
        self.say('suction supervisor ready')
        while self.sup.step(self.dt) != -1:
            rclpy.spin_once(self.ros, timeout_sec=0.0)
            while self.queue:
                self.handle(self.queue.pop(0))
            if self.box is not None:
                self.follow()
        self.ros.destroy_node()


def main():
    SuctionSupervisor().run()


if __name__ == '__main__':
    main()
