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
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav2_msgs.srv import LoadMap
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import (DurabilityPolicy, QoSProfile, ReliabilityPolicy,
                       qos_profile_sensor_data)
from sensor_msgs.msg import LaserScan


def map_file(name):
    return os.path.join(get_package_share_directory('omniman_navigation'), 'maps', name + '.yaml')


def pgm_size(path):
    with open(path, 'rb') as f:
        tokens: list = []
        while len(tokens) < 4:
            tokens += f.readline().split(b'#')[0].split()
    return int(tokens[1]), int(tokens[2])


def map_expected(yaml_path):
    """(origin_x, origin_y, width, height in cells) of a map yaml."""
    with open(yaml_path) as f:
        meta = yaml.safe_load(f)
    image = meta['image']
    if not os.path.isabs(image):
        image = os.path.join(os.path.dirname(yaml_path), image)
    width, height = pgm_size(image)
    return float(meta['origin'][0]), float(meta['origin'][1]), width, height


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
    width, height = pgm_size(image)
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
        self.seen: dict[str, Any] = {'map': None, 'mask': None, 'costmap': None, 'amcl': None}
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        volatile = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
        for key, topic, kind, qos in (
                ('map', '/map', OccupancyGrid, latched),
                ('mask', '/keepout_filter_mask', OccupancyGrid, latched),
                ('costmap', '/global_costmap/costmap', OccupancyGrid, volatile),
                ('amcl', '/amcl_pose', PoseWithCovarianceStamped, latched)):
            self.nav.create_subscription(
                kind, topic, lambda msg, key=key: self.seen.__setitem__(key, msg), qos)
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

    def _wait(self, what, check, timeout):
        """Spin until check() is true; False (with a warning) on timeout."""
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            rclpy.spin_once(self.nav, timeout_sec=0.1)
            if check():
                return True
        self.log.warn(f'{what}: not confirmed after {timeout:.0f} s, going on')
        return False

    def _is_map(self, key, yaml_path, tolerance):
        """The latest message on `key` is the map in yaml_path: same origin,
        and the same size unless the topic is a costmap (other resolution)."""
        msg = self.seen[key]
        if msg is None:
            return False
        ox, oy, width, height = map_expected(yaml_path)
        info = msg.info
        same_origin = (abs(info.origin.position.x - ox) < tolerance
                       and abs(info.origin.position.y - oy) < tolerance)
        if key == 'costmap':
            return same_origin
        return same_origin and info.width == width and info.height == height

    def switch_map(self, name, place):
        """Load map `name` and its keepout, wait until both are really there,
        tell AMCL the robot is at `place` (in the new map) and wait until AMCL
        agrees, then clear the costmaps and wait until the global costmap has
        the new map. Tries again until the loading works."""
        mask = keepout_file(name)
        while True:
            self.log.info(f'switching to map {name}, robot at {place}')
            if (self._load(self.map_client, map_file(name), 'map')
                    and self._load(self.mask_client, mask, 'keepout')):
                break
            self.log.warn('map switch failed, trying again')
            time.sleep(2.0)
        self._wait('map', lambda: self._is_map('map', map_file(name), 1e-3), 20.0)
        self._wait('keepout', lambda: self._is_map('mask', mask, 1e-3), 20.0)
        self.set_pose(place)
        cleared = self.nav.get_clock().now()
        self.nav.clearAllCostmaps()

        def costmap_ready():
            msg = self.seen['costmap']
            return (msg is not None and self._is_map('costmap', map_file(name), 0.06)
                    and rclpy.time.Time.from_msg(msg.header.stamp) > cleared)

        self._wait('global costmap', costmap_ready, 20.0)
        settle = float(self.settings.get('map_switch_settle_s', 3.0))
        self.log.info(f'waiting {settle:.0f} s for the costmaps to fill with the lidar')
        end = time.monotonic() + settle
        while time.monotonic() < end:
            rclpy.spin_once(self.nav, timeout_sec=0.1)
        self.log.info(f'on map {name}, ready')

    def set_pose(self, place):
        """Tell AMCL the robot stands at `place` (in the current map) and wait
        until AMCL reports a pose close to it. The robot must really be there."""
        target = self.poses[place]
        want_yaw = math.radians(float(target['yaw']))
        pub = self.nav.initial_pose_pub
        end = time.monotonic() + 10.0
        while pub.get_subscription_count() == 0 and time.monotonic() < end:
            time.sleep(0.2)
        for attempt in range(3):
            sent = self.nav.get_clock().now()
            self.log.info(f'robot at {place}: telling AMCL')
            self.nav.setInitialPose(self.pose(place))

            def agrees():
                msg = self.seen['amcl']
                if msg is None or rclpy.time.Time.from_msg(msg.header.stamp) <= sent:
                    return False
                p, q = msg.pose.pose.position, msg.pose.pose.orientation
                yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                                 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
                off = math.atan2(math.sin(yaw - want_yaw), math.cos(yaw - want_yaw))
                return (math.hypot(p.x - float(target['x']), p.y - float(target['y'])) < 0.3
                        and abs(off) < math.radians(20.0))

            end = time.monotonic() + 10.0
            while time.monotonic() < end:
                rclpy.spin_once(self.nav, timeout_sec=0.1)
                if agrees():
                    self.log.info(f'AMCL agrees: robot at {place}')
                    return
            self.log.warn(f'AMCL has not accepted {place} yet (try {attempt + 1}/3)')
        self.log.warn(f'AMCL never confirmed {place}, going on')

    def wait(self, seconds, why):
        """Stand still for `seconds`."""
        self.log.info(f'waiting {seconds:.0f} s: {why}')
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self.nav, timeout_sec=0.1)

    def stop(self):
        self.nav.cancelTask()
        self.log.warn('stopped')

    def close(self):
        self.nav.destroy_node()
        rclpy.try_shutdown()
