"""
Plain Nav2 helpers for the elevator trips (building_trip.py, building_b_trip.py).

    trip = Trip('building_trip')
    trip.go('a4f_elevator')            Nav2 goal, sent again until it arrives
    trip.wait_door('front', True)      lidar: door ahead open
    trip.drive(1.5)                    straight forward (drive_on_heading)
    trip.wait_door('back', False)      lidar: door behind closed
    trip.switch_map('A1F_v4', 'a1f_elevator')   load map + keepout, AMCL at the place
    trip.set_pose('b1f_enter')         AMCL at the place, on the current map

Places come from config/poses.yaml, settings from config/mission.yaml, maps
from omniman_navigation/maps.
"""

import math
import os
import time
from typing import Any, Optional

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from nav2_msgs.srv import LoadMap
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


def map_file(name):
    return os.path.join(get_package_share_directory('omniman_navigation'), 'maps', name + '.yaml')


def keepout_file(name):
    """<map>_keepout.yaml if there is one, else an all-free mask of the map's size."""
    path = map_file(name)
    base = os.path.splitext(path)[0]
    if os.path.exists(base + '_keepout.yaml'):
        return base + '_keepout.yaml'
    with open(path) as f:
        meta = yaml.safe_load(f)
    image = meta['image']
    if not os.path.isabs(image):
        image = os.path.join(os.path.dirname(path), image)
    with open(image, 'rb') as f:
        tokens: list = []
        while len(tokens) < 4:
            tokens += f.readline().split(b'#')[0].split()
    width, height = int(tokens[1]), int(tokens[2])
    out_dir = '/tmp/omniman_keepout'
    os.makedirs(out_dir, exist_ok=True)
    out = os.path.join(out_dir, name + '_keepout')
    with open(out + '.pgm', 'wb') as f:
        f.write(b'P5\n%d %d\n255\n' % (width, height) + b'\xfe' * (width * height))
    meta.update({'image': out + '.pgm', 'mode': 'trinary', 'negate': 0})
    with open(out + '.yaml', 'w') as f:
        yaml.safe_dump(meta, f)
    return out + '.yaml'


class Trip:

    def __init__(self, node_name):
        rclpy.init()
        self.nav = BasicNavigator(node_name=node_name)
        self.log = self.nav.get_logger()
        config_dir = os.path.join(get_package_share_directory('omniman_vla'), 'config')
        with open(os.path.join(config_dir, 'mission.yaml')) as f:
            self.settings = yaml.safe_load(f)['settings']
        with open(os.path.join(config_dir, 'poses.yaml')) as f:
            self.poses = yaml.safe_load(f) or {}
        self.latest: dict[str, Any] = {'scan': None, 'at': 0.0}
        self.nav.create_subscription(LaserScan, '/scan', self._on_scan, qos_profile_sensor_data)
        self.map_client = self.nav.create_client(LoadMap, '/map_server/load_map')
        self.mask_client = self.nav.create_client(LoadMap, '/filter_mask_server/load_map')

    def _on_scan(self, msg):
        self.latest['scan'], self.latest['at'] = msg, time.monotonic()

    def missing(self, places, maps):
        """What is not there yet, as a list of lines (empty = ready)."""
        lines = [f'place {p}: not in poses.yaml' for p in places if p not in self.poses]
        lines += [f'map {m}: {map_file(m)} not found' for m in maps
                  if not os.path.exists(map_file(m))]
        return lines

    def wait_for_nav2(self):
        self.log.info('waiting for Nav2...')
        self.nav.nav_to_pose_client.wait_for_server()
        self.nav.drive_on_heading_client.wait_for_server()

    def pose(self, place):
        p = self.poses[place]
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = self.nav.get_clock().now().to_msg()
        pose.pose.position.x = float(p['x'])
        pose.pose.position.y = float(p['y'])
        yaw = math.radians(float(p['yaw']))
        pose.pose.orientation.z = math.sin(yaw / 2.0)
        pose.pose.orientation.w = math.cos(yaw / 2.0)
        return pose

    def go(self, place):
        """Nav2 goal to the place; every time Nav2 gives up, send it again."""
        while True:
            self.log.info(f'going to {place}')
            self.nav.goToPose(self.pose(place))
            while not self.nav.isTaskComplete():
                pass
            result = self.nav.getResult()
            if result == TaskResult.SUCCEEDED:
                self.log.info(f'at {place}')
                return
            self.log.warn(f'Nav2 did not reach {place} ({result.name}), sending it again')
            time.sleep(1.0)

    def free_distance(self, facing):
        """Median lidar range within door_half_angle_deg of straight ahead
        ('front') or behind ('back'); None without a recent scan."""
        scan = self.latest['scan']
        if scan is None or time.monotonic() - self.latest['at'] > 1.0:
            return None
        centre = math.radians(float(self.settings['lidar_front_deg'])
                              + (180.0 if facing == 'back' else 0.0))
        half = math.radians(float(self.settings['door_half_angle_deg']))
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

    def wait_door(self, facing, want_open):
        """Wait until the door ahead/behind is open (want_open) or closed:
        free distance above / below door_open_<ahead|behind>_m for
        door_open_hold_s."""
        key = 'door_open_ahead_m' if facing == 'front' else 'door_open_behind_m'
        need = float(self.settings[key])
        hold = float(self.settings['door_open_hold_s'])
        word = 'open' if want_open else 'closed'
        since: Optional[float] = None
        last_log = 0.0
        while True:
            rclpy.spin_once(self.nav, timeout_sec=0.1)
            dist = self.free_distance(facing)
            now = time.monotonic()
            if dist is not None and (dist > need) == want_open:
                since = since if since is not None else now
                if now - since >= hold:
                    self.log.info(f'door {facing} {word} ({dist:.2f} m)')
                    return
            else:
                since = None
            if now - last_log > 2.0:
                shown = 'no scan' if dist is None else f'{dist:.2f} m'
                self.log.info(f'waiting for the door {facing} to be {word}: {shown} free, '
                              f'open above {need:.2f} m')
                last_log = now

    def drive(self, distance):
        """Straight forward `distance` metres. Whenever Nav2 stops the drive
        (something in the way), wait a second and drive the rest, until the
        whole distance is done."""
        speed = float(self.settings['drive_speed'])
        left = distance
        while left > 0.05:
            self.log.info(f'driving forward {left:.2f} m')
            self.nav.driveOnHeading(left, speed, int(left / speed * 2.0 + 10.0))
            travelled = 0.0
            while not self.nav.isTaskComplete():
                feedback = self.nav.getFeedback()
                if feedback is not None:
                    travelled = float(feedback.distance_traveled)
            result = self.nav.getResult()
            if result == TaskResult.SUCCEEDED:
                return
            left -= travelled
            self.log.warn(f'drive stopped ({result.name}), {left:.2f} m left, trying again')
            time.sleep(1.0)

    def _load(self, client, path, what):
        if not client.wait_for_service(timeout_sec=10.0):
            self.log.error(f'{client.srv_name} not available')
            return False
        req = LoadMap.Request()
        req.map_url = path
        future = client.call_async(req)
        rclpy.spin_until_future_complete(self.nav, future, timeout_sec=30.0)
        res = future.result()
        if res is None or res.result != LoadMap.Response.RESULT_SUCCESS:
            self.log.error(f'could not load {what} {path}')
            return False
        return True

    def switch_map(self, name, place):
        """Load map `name` and its keepout, then tell AMCL the robot is at
        `place` (in the new map). Tries again until it works."""
        while True:
            self.log.info(f'switching to map {name}, robot at {place}')
            if (self._load(self.map_client, map_file(name), 'map')
                    and self._load(self.mask_client, keepout_file(name), 'keepout')):
                break
            self.log.warn('map switch failed, trying again')
            time.sleep(2.0)
        time.sleep(1.0)
        self.set_pose(place)
        self.log.info(f'on map {name}')

    def set_pose(self, place):
        """Tell AMCL the robot stands at `place` (in the current map), then
        clear the costmaps. The robot must really be there."""
        pub = self.nav.initial_pose_pub
        end = time.monotonic() + 10.0
        while pub.get_subscription_count() == 0 and time.monotonic() < end:
            time.sleep(0.2)
        self.log.info(f'robot at {place}')
        for _ in range(2):
            self.nav.setInitialPose(self.pose(place))
            time.sleep(1.0)
        time.sleep(1.0)
        self.nav.clearAllCostmaps()

    def stop(self):
        self.nav.cancelTask()
        self.log.warn('stopped')

    def close(self):
        self.nav.destroy_node()
        rclpy.try_shutdown()
