#!/usr/bin/env python3
"""
4th floor trip with the plain Nav2 API: lab -> elevator door -> wait for the
door to open -> drive into the car, then stop.

  1. Send a Nav2 goal to a4f_elevator (poses.yaml, facing the door). If Nav2
     aborts, send it again, until it arrives.
  2. Watch /scan until the space straight ahead is free (the door is open).
  3. Drive straight forward elevator_drive_m (Nav2 drive_on_heading).

Needs: Nav2 running on map A4F with the robot localised (set the pose in
RViz), and the place a4f_elevator in poses.yaml. Settings (door distance,
speed, ride distance) are in config/mission.yaml.

Run:  ros2 run omniman_vla building_trip.py
"""

import math
import os
import time
from typing import Any

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

PLACE = 'a4f_elevator'


def load_config():
    config_dir = os.path.join(get_package_share_directory('omniman_vla'), 'config')
    with open(os.path.join(config_dir, 'mission.yaml')) as f:
        settings = yaml.safe_load(f)['settings']
    with open(os.path.join(config_dir, 'poses.yaml')) as f:
        poses = yaml.safe_load(f)
    return settings, poses


def make_pose(nav, place):
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.header.stamp = nav.get_clock().now().to_msg()
    pose.pose.position.x = float(place['x'])
    pose.pose.position.y = float(place['y'])
    yaw = math.radians(float(place['yaw']))
    pose.pose.orientation.z = math.sin(yaw / 2.0)
    pose.pose.orientation.w = math.cos(yaw / 2.0)
    return pose


def free_distance(scan, settings):
    """Median range within door_half_angle_deg of straight ahead, or None."""
    if scan is None:
        return None
    centre = math.radians(float(settings['lidar_front_deg']))
    half = math.radians(float(settings['door_half_angle_deg']))
    ranges = []
    for i, r in enumerate(scan.ranges):
        angle = scan.angle_min + i * scan.angle_increment
        off = math.atan2(math.sin(angle - centre), math.cos(angle - centre))
        if abs(off) <= half and math.isfinite(r) and scan.range_min <= r <= scan.range_max:
            ranges.append(r)
    if not ranges:
        return None
    ranges.sort()
    return ranges[len(ranges) // 2]


def main():
    rclpy.init()
    nav = BasicNavigator(node_name='building_trip')
    log = nav.get_logger()
    settings, poses = load_config()
    if PLACE not in poses:
        log.error(f'place {PLACE} is not in poses.yaml')
        return

    latest: dict[str, Any] = {'scan': None, 'at': 0.0}

    def on_scan(msg):
        latest['scan'], latest['at'] = msg, time.monotonic()

    nav.create_subscription(LaserScan, '/scan', on_scan, qos_profile_sensor_data)

    log.info('waiting for Nav2...')
    nav.nav_to_pose_client.wait_for_server()
    nav.drive_on_heading_client.wait_for_server()

    try:
        while True:
            log.info(f'going to {PLACE}')
            nav.goToPose(make_pose(nav, poses[PLACE]))
            while not nav.isTaskComplete():
                pass
            result = nav.getResult()
            if result == TaskResult.SUCCEEDED:
                break
            log.warn(f'Nav2 did not reach {PLACE} ({result.name}), sending it again')
            time.sleep(1.0)
        log.info(f'at {PLACE}')

        need = float(settings['door_open_ahead_m'])
        hold = float(settings['door_open_hold_s'])
        open_since, last_log = None, 0.0
        while True:
            rclpy.spin_once(nav, timeout_sec=0.1)
            fresh = time.monotonic() - latest['at'] < 1.0
            dist = free_distance(latest['scan'], settings) if fresh else None
            now = time.monotonic()
            if dist is not None and dist > need:
                open_since = open_since or now
                if now - open_since >= hold:
                    break
            else:
                open_since = None
            if now - last_log > 2.0:
                shown = 'no scan' if dist is None else f'{dist:.2f} m'
                log.info(f'waiting for the door: {shown} free ahead, open above {need:.2f} m')
                last_log = now
        log.info('door open')

        ride = float(settings['elevator_drive_m'])
        speed = float(settings['drive_speed'])
        nav.driveOnHeading(ride, speed, int(ride / speed * 2.0 + 10.0))
        while not nav.isTaskComplete():
            pass
        log.info(f'drive in: {nav.getResult().name}')
    except KeyboardInterrupt:
        nav.cancelTask()
        log.warn('stopped')
    finally:
        nav.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
