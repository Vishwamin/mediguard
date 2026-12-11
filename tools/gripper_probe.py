#!/usr/bin/env python3
"""Prints where the gripper's links are relative to tool0 (the arm's flange frame)."""
import rclpy
from moveit_msgs.srv import GetPositionFK
from rclpy.node import Node

LINKS = ['tool0', 'palm', 'finger_1_link_3', 'finger_2_link_3', 'finger_middle_link_3']


def rotate_inv(q, v):
    x, y, z, w = -q[0], -q[1], -q[2], q[3]
    vx, vy, vz = v
    tx = 2 * (y * vz - z * vy)
    ty = 2 * (z * vx - x * vz)
    tz = 2 * (x * vy - y * vx)
    return (vx + w * tx + (y * tz - z * ty),
            vy + w * ty + (z * tx - x * tz),
            vz + w * tz + (x * ty - y * tx))


def main():
    rclpy.init()
    node = Node('gripper_probe')
    client = node.create_client(GetPositionFK, '/compute_fk')
    if not client.wait_for_service(timeout_sec=10):
        print('FAILED: /compute_fk not available (is mediguard_moveit_launch.py running?)')
        return 1
    req = GetPositionFK.Request()
    req.header.frame_id = 'base_link'
    req.fk_link_names = LINKS
    future = client.call_async(req)
    rclpy.spin_until_future_complete(node, future)
    res = future.result()
    if res.error_code.val != 1:
        print('FAILED: error code', res.error_code.val)
        return 1
    poses = dict(zip(res.fk_link_names, res.pose_stamped))
    t = poses['tool0'].pose
    q = (t.orientation.x, t.orientation.y, t.orientation.z, t.orientation.w)
    p0 = (t.position.x, t.position.y, t.position.z)
    print('positions in base_link frame (m), then offset from tool0 in the tool0 frame')
    for name in LINKS:
        p = poses[name].pose.position
        d = (p.x - p0[0], p.y - p0[1], p.z - p0[2])
        o = rotate_inv(q, d)
        print(f'{name:22s} base=({p.x:+.3f},{p.y:+.3f},{p.z:+.3f})  tool0-frame=({o[0]:+.3f},{o[1]:+.3f},{o[2]:+.3f})')
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
