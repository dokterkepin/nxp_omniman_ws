#!/usr/bin/env python3
"""ROBOT: store where the robot is now (map -> base_footprint) as a place in
omniman_vla/config/poses.yaml.   usage: save_place.py NAME

Navigation must be running and localized on the map the place belongs to.
Replaces the line of an existing place with the same name, otherwise appends
one; the rest of the file (comments included) is left as it is.
"""
import math
import os
import re
import sys

import rclpy
from rclpy.duration import Duration
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

POSES = os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', 'config', 'poses.yaml')


def robot_pose(timeout_s=5.0):
    rclpy.init()
    node = rclpy.create_node('save_place')
    buf = Buffer()
    TransformListener(buf, node)
    end = node.get_clock().now() + Duration(seconds=timeout_s)
    try:
        while node.get_clock().now() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
            if buf.can_transform('map', 'base_footprint', Time()):
                t = buf.lookup_transform('map', 'base_footprint', Time()).transform
                q = t.rotation
                yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
                return t.translation.x, t.translation.y, math.degrees(yaw)
        return None
    finally:
        node.destroy_node()
        rclpy.shutdown()


def main():
    if len(sys.argv) != 2 or not re.fullmatch(r'[A-Za-z0-9_]+', sys.argv[1]):
        sys.exit('usage: save_place.py NAME   (letters, numbers and _ only)')
    name = sys.argv[1]
    pose = robot_pose()
    if pose is None:
        sys.exit('No map -> base_footprint transform. Is Navigation running and localized?')
    line = f'{name}: {{x: {pose[0]:.3f}, y: {pose[1]:.3f}, yaw: {pose[2]:.1f}}}\n'
    with open(POSES) as f:
        lines = f.readlines()
    for i, old in enumerate(lines):
        if old.startswith(name + ':'):
            print(f'was: {old.strip()}')
            lines[i] = line
            break
    else:
        if lines and not lines[-1].endswith('\n'):
            lines[-1] += '\n'
        lines.append(line)
    with open(POSES, 'w') as f:
        f.writelines(lines)
    print(f'saved: {line.strip()}')


if __name__ == '__main__':
    main()
