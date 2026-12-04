"""The steps a mission is made of: Navigate, Align, ArmPose, PolicyStep,
Holding, together() to run steps at the same time, search_align() to look for
a target from several arm poses, and attempts() to try some of them again.
For trips between maps: SwitchMap, DriveStraight, WaitDoorOpen, WaitFloor."""

import math
import os
import time

import py_trees
from omniman_interfaces.srv import AcquireControl, ReleaseControl, RunPolicy
from nav2_msgs.srv import ClearEntireCostmap, LoadMap
from nav2_simple_commander.robot_navigator import TaskResult
from py_trees.common import Status
from builtin_interfaces.msg import Duration
from std_msgs.msg import String
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from .policy_info import policy_info
from .robot import ARM, ARM_JOINTS, ARM_TOPIC, GRIPPER_JOINT, NAV, make_pose
from .step import Step


class Navigate(Step):
    """Drive to a place in poses.yaml: acquire "nav", drive with Nav2, wait
    until the base is still, release. Cancelled (and released) if interrupted
    or if control is taken away."""

    # What the failure says when Nav2 does not finish the drive.
    not_finished = 'Nav2 did not reach it'

    def __init__(self, robot, place, settle_timeout_s=None,
                 service_wait_s=None):
        super().__init__(f'nav to {place}', robot)
        self.place = place
        self.times = {'settle_timeout_s': settle_timeout_s, 'service_wait_s': service_wait_s}

    def start_drive(self):
        """Send the Nav2 goal; None if sent, else why not. A subclass that
        drives some other way (DriveStraight) replaces only this."""
        r = self.robot
        pose = r.cfg['poses'][self.place]
        self.log.info(f'{self.name} (x={pose["x"]:.2f}, y={pose["y"]:.2f}, '
                      f'yaw={pose["yaw"]:.0f})')
        r.nav.goToPose(make_pose(r.nav, pose))
        return None

    def initialise(self):
        self.phase, self.future, self.since, self.noted = 'acquire', None, time.monotonic(), 0.0
        self.feedback_message = ''

    def update(self):
        r = self.robot
        if self.phase == 'acquire':
            if self.future is None:
                req = AcquireControl.Request()
                req.owner = NAV
                req.node = r.nav.get_fully_qualified_name()
                self.future = self.send(r.acquire, req)
                if self.future == 'gone':
                    return Status.FAILURE
            elif self.future.done():
                res, self.future = self.future.result(), None
                if res is not None and res.success:
                    self.phase, self.since = 'owner', time.monotonic()
                else:
                    self.feedback_message = ('waiting for control: '
                                             f'{res.message if res else "no answer"}')
                    if time.monotonic() - self.noted > 5.0:
                        self.log.info(f'{self.name}: {self.feedback_message}')
                        self.noted = time.monotonic()
            return Status.RUNNING
        if self.phase == 'owner':
            # /control/owner must say so too, or a takeover check reads stale.
            if r.owner == NAV or time.monotonic() - self.since > 3.0:
                why = self.start_drive()
                if why:
                    r.release()
                    self.phase = 'done'
                    return self.fail(why)
                self.phase = 'drive'
            return Status.RUNNING
        if self.phase == 'drive':
            if r.owner != NAV:
                r.nav.cancelTask()
                self.phase = 'done'
                return self.fail(f'control taken by {r.owner or "a force release"}')
            if not r.nav.isTaskComplete():
                return Status.RUNNING
            result = r.nav.getResult()
            if result != TaskResult.SUCCEEDED:
                r.release()
                self.phase = 'done'
                return self.fail(f'{self.not_finished} ({getattr(result, "name", result)})')
            self.phase, self.since = 'settle', time.monotonic()
            return Status.RUNNING
        status = self.settle(self.since)
        if status != Status.RUNNING:
            r.release()
            self.phase = 'done'
        if status == Status.SUCCESS:
            return self.succeed('arrived')
        return status

    def progress(self):
        r = self.robot
        if self.phase == 'acquire':
            return f'/control/acquire: waiting, /control/owner is "{r.owner or "nobody"}"'
        if self.phase == 'owner':
            return f'/control/owner: waiting for it to say "{NAV}"'
        if self.phase == 'drive':
            fb = r.nav.getFeedback()
            left = f'{fb.distance_remaining:.2f} m left' if fb else 'no feedback yet'
            return f'Nav2 navigate_to_pose: {left}'
        vx, vy, wz = r.twist
        return (f'/mecanum_drive_controller/odometry: vx {vx:+.3f} vy {vy:+.3f} m/s, '
                f'wz {wz:+.3f} rad/s (still = under {r.settings["still_linear"]} m/s, '
                f'{r.settings["still_angular"]} rad/s)')

    def terminate(self, new_status):
        if self.interrupted(new_status) and self.phase in ('owner', 'drive', 'settle'):
            self.robot.nav.cancelTask()
            self.robot.release()
            self.log.warn(f'{self.name}: interrupted - navigation cancelled')


class DriveStraight(Navigate):
    """Drive straight forward (distance_m > 0) or backward (< 0) without a map,
    e.g. into and out of an elevator: Nav2's DriveOnHeading / BackUp behaviours
    (BasicNavigator.driveOnHeading / backup), which stop for obstacles in the
    local costmap. Holds "nav" like Navigate, and waits for the base to be still.
    drive_speed (mission.yaml) is the speed unless the mission gives one."""

    not_finished = 'Nav2 did not finish the straight drive'

    def __init__(self, robot, distance_m, speed=None, settle_timeout_s=None,
                 service_wait_s=None):
        Step.__init__(self, f'drive {"forward" if distance_m > 0 else "back"} '
                            f'{abs(distance_m):.2f} m', robot)
        self.distance = float(distance_m)
        self.speed = speed
        self.times = {'settle_timeout_s': settle_timeout_s, 'service_wait_s': service_wait_s}

    def start_drive(self):
        r = self.robot
        dist = abs(self.distance)
        speed = float(self.speed if self.speed is not None else r.settings['drive_speed'])
        allowance = int(dist / speed * 2.0 + 10.0)      # twice the time it should take
        backward = self.distance < 0
        client = r.nav.backup_client if backward else r.nav.drive_on_heading_client
        behaviour = 'backup' if backward else 'drive_on_heading'
        # BasicNavigator would wait for ever for a missing server.
        if not client.server_is_ready():
            return (f"Nav2's {behaviour} behaviour is not running - it must be in "
                    'behavior_server.behavior_plugins (nav2_params.yaml)')
        self.log.info(f'{self.name} at {speed:.2f} m/s')
        sent = (r.nav.backup(dist, speed, allowance) if backward
                else r.nav.driveOnHeading(dist, speed, allowance))
        return None if sent else f'Nav2 refused the {behaviour} goal'

    def progress(self):
        if self.phase != 'drive':
            return super().progress()
        fb = self.robot.nav.getFeedback()
        done = getattr(fb, 'distance_traveled', None) if fb else None
        moved = f'{done:.2f}' if done is not None else '?'
        return (f'Nav2 {"backup" if self.distance < 0 else "drive_on_heading"}: '
                f'{moved} of {abs(self.distance):.2f} m')


class SwitchMap(Step):
    """Change to another map while the robot stands at a known place on it:
    load the map (and its keepout mask) into Nav2, tell AMCL where the robot
    is, wait until AMCL agrees, then clear the costmaps of the old map's
    obstacles. Maps are listed under `maps:` in mission.yaml; the place is in
    poses.yaml, in that map's coordinates. Does not move the robot."""

    def __init__(self, robot, map_name, place, timeout_s=None, service_wait_s=None):
        super().__init__(f'switch to map {map_name} at {place}', robot)
        self.map_name, self.place = map_name, place
        self.times = {'switch_map_timeout_s': timeout_s, 'service_wait_s': service_wait_s}

    def initialise(self):
        self.phase, self.future, self.since = 'map', None, time.monotonic()
        self.first_sent = self.last_sent = None
        self.feedback_message = ''
        entry = self.robot.cfg['maps'][self.map_name]
        self.files = {'map': map_path(entry['map']),
                      'mask': map_path(entry['keepout']) if entry.get('keepout') else None}

    def _load(self, client, path, then):
        """Ask a map server to load path; RUNNING until it answers."""
        if self.future is None:
            req = LoadMap.Request()
            req.map_url = path
            self.future = self.send(client, req)
            if self.future == 'gone':
                return Status.FAILURE
            return Status.RUNNING
        if not self.future.done():
            return Status.RUNNING
        res, self.future = self.future.result(), None
        if res is None or res.result != LoadMap.Response.RESULT_SUCCESS:
            code = res.result if res is not None else 'no answer'
            return self.fail(f'{client.srv_name} could not load {path} (result {code})')
        self.log.info(f'{self.name}: {client.srv_name} loaded {os.path.basename(path)}')
        self.phase, self.since = then, time.monotonic()
        return Status.RUNNING

    def update(self):
        r = self.robot
        if self.phase == 'map':
            return self._load(r.nav.change_maps_srv, self.files['map'],
                              'mask' if self.files['mask'] else 'pose')
        if self.phase == 'mask':
            return self._load(r.mask_load, self.files['mask'], 'pose')
        if self.phase == 'pose':
            return self._relocalize()
        if self.phase in ('clear_global', 'clear_local'):
            client = (r.nav.clear_costmap_global_srv if self.phase == 'clear_global'
                      else r.nav.clear_costmap_local_srv)
            if self.future is None:
                self.future = self.send(client, ClearEntireCostmap.Request())
                return Status.FAILURE if self.future == 'gone' else Status.RUNNING
            if not self.future.done():
                return Status.RUNNING
            self.future = None
            if self.phase == 'clear_global':
                self.phase, self.since = 'clear_local', time.monotonic()
                return Status.RUNNING
            self.phase = 'done'
            x, y, yaw = r.amcl_pose
            return self.succeed(f'on {self.map_name}, AMCL at x={x:.2f} y={y:.2f} '
                                f'yaw={math.degrees(yaw):.0f}')
        return Status.FAILURE

    def _relocalize(self):
        """Tell AMCL the place, again every second until a pose it publishes
        afterwards is within relocalize_tolerance_m / _deg of it - AMCL takes
        the new map when it arrives, which can reset it."""
        r = self.robot
        now = time.monotonic()
        target = r.cfg['poses'][self.place]
        if self.last_sent is None or now - self.last_sent >= 1.0:
            r.nav.setInitialPose(make_pose(r.nav, target))
            self.first_sent = self.first_sent or now
            self.last_sent = now
        if r.amcl_pose is not None and r.amcl_at > self.first_sent:
            off_m, off_deg = pose_offset(r.amcl_pose, target)
            self.feedback_message = (f'AMCL is {off_m:.2f} m / {off_deg:.0f} deg from '
                                     f'{self.place}')
            if (off_m <= float(r.settings['relocalize_tolerance_m'])
                    and off_deg <= float(r.settings['relocalize_tolerance_deg'])):
                self.phase, self.since = 'clear_global', now
                return Status.RUNNING
        else:
            self.feedback_message = 'waiting for /amcl_pose after the initial pose'
        if now - self.first_sent > self.seconds('switch_map_timeout_s'):
            return self.fail(f'AMCL did not settle at {self.place} within '
                             f'{self.seconds("switch_map_timeout_s"):.0f}s '
                             f'({self.feedback_message})')
        return Status.RUNNING

    def progress(self):
        if self.phase == 'map':
            return f'/map_server/load_map: {os.path.basename(self.files["map"])}'
        if self.phase == 'mask':
            return f'/filter_mask_server/load_map: {os.path.basename(self.files["mask"])}'
        if self.phase == 'pose':
            return f'/initialpose -> /amcl_pose: {self.feedback_message}'
        return f'clearing the costmaps ({self.phase})'


class WaitDoorOpen(Step):
    """Wait until the lidar sees an open door: the free distance straight ahead
    ('front') or straight behind ('back') above open_m, for door_open_hold_s.
    For an elevator: in front from the waiting place (closed door about 1 m
    away, the open car deeper), behind from inside the car. Never moves."""

    def __init__(self, robot, facing='front', open_m=None, timeout_s=None):
        super().__init__(f'wait for the door {"ahead" if facing == "front" else "behind"}',
                         robot)
        self.facing = facing
        self.open_m = open_m
        self.times = {'door_wait_timeout_s': timeout_s}

    def initialise(self):
        self.since, self.open_since, self.feedback_message = time.monotonic(), None, ''

    def update(self):
        r = self.robot
        key = 'door_open_ahead_m' if self.facing == 'front' else 'door_open_behind_m'
        need = float(self.open_m if self.open_m is not None else r.settings[key])
        dist, beams = r.free_distance(self.facing)
        now = time.monotonic()
        if dist is None:
            self.open_since = None
            self.feedback_message = 'no recent /scan with a valid beam that way'
        else:
            self.feedback_message = (f'{dist:.2f} m free {self.facing} ({beams} beams), '
                                     f'open above {need:.2f} m')
            if dist > need:
                self.open_since = self.open_since or now
                if now - self.open_since >= float(r.settings['door_open_hold_s']):
                    return self.succeed(f'open: {dist:.2f} m free {self.facing}')
            else:
                self.open_since = None
        limit = self.seconds('door_wait_timeout_s')
        if limit > 0 and now - self.since > limit:
            return self.fail(f'door did not open within {limit:.0f}s ({self.feedback_message})')
        return Status.RUNNING

    def progress(self):
        return f'/scan: {self.feedback_message}'


class WaitFloor(Step):
    """Wait for a person to confirm the elevator arrived at `floor`, once its
    door is open there:
        ros2 topic pub --once /elevator/arrived std_msgs/msg/Int32 "{data: <floor>}"
    Only a message sent after this step started counts; another floor number
    is reported and ignored. Never moves."""

    def __init__(self, robot, floor, timeout_s=None):
        super().__init__(f'wait for floor {floor}', robot)
        self.floor = int(floor)
        self.times = {'floor_wait_timeout_s': timeout_s}

    def initialise(self):
        self.since, self.seen_at = time.monotonic(), 0.0
        self.feedback_message = f'press {self.floor} in the elevator'
        self.log.info(f'{self.name}: press {self.floor} in the elevator; when its door opens '
                      'there, run:  ros2 topic pub --once /elevator/arrived '
                      f'std_msgs/msg/Int32 "{{data: {self.floor}}}"')

    def update(self):
        r = self.robot
        if r.floor_at > self.since and r.floor_at != self.seen_at:
            self.seen_at = r.floor_at
            if r.floor == self.floor:
                return self.succeed(f'arrived at floor {self.floor}')
            self.log.warn(f'{self.name}: got floor {r.floor} on /elevator/arrived - '
                          f'still waiting for {self.floor}')
        limit = self.seconds('floor_wait_timeout_s')
        if limit > 0 and time.monotonic() - self.since > limit:
            return self.fail(f'no confirmation of floor {self.floor} within {limit:.0f}s')
        return Status.RUNNING

    def progress(self):
        return f'/elevator/arrived: waiting for {self.floor}'


class Abort(Step):
    """Fails at once with `reason` - for a mission that cannot start, e.g. a
    place or a map it needs is missing."""

    def __init__(self, robot, reason):
        super().__init__('cannot start', robot)
        self.reason = reason

    def update(self):
        return self.fail(self.reason)


def map_path(name):
    """A map file from mission.yaml `maps:` - absolute, or a file in
    omniman_navigation's maps/ folder (installed: rebuild after adding one)."""
    if os.path.isabs(name):
        return name
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(get_package_share_directory('omniman_navigation'), 'maps', name)


def pose_offset(pose, place):
    """(metres, degrees) between an (x, y, yaw-rad) pose and a poses.yaml place."""
    dx, dy = pose[0] - float(place['x']), pose[1] - float(place['y'])
    dyaw = math.degrees(pose[2]) - float(place['yaw'])
    dyaw = abs((dyaw + 180.0) % 360.0 - 180.0)
    return math.hypot(dx, dy), dyaw


class Align(Step):
    """visual_align to `target` - any text, e.g. 'yellow cup lid': the
    detector looks for exactly this - then wait for the base to be still.
    Stopped if interrupted. When it ends the prompt is cleared, so the
    detector goes idle (it only shows the camera picture) until the next one."""

    def __init__(self, robot, target, timeout_s=None, settle_timeout_s=None,
                 service_wait_s=None):
        super().__init__(f'align to "{target}"', robot)
        self.target = target
        # timeout_s: give up on visual_align after this long (None = wait for
        # it; visual_align has its own limits in visual_align.yaml).
        self.timeout_s = timeout_s
        self.times = {'settle_timeout_s': settle_timeout_s, 'service_wait_s': service_wait_s}

    def initialise(self):
        self.robot.target_pub.publish(String(data=self.target))
        self.active = True              # the detector has our prompt until terminate()
        self.future = None
        self.phase, self.busy_seen, self.since = 'call', False, time.monotonic()
        self.start_pose = self.robot.pose
        self.feedback_message = ''

    def update(self):
        r = self.robot
        if self.phase == 'call':
            if self.future is None:
                self.future = self.send(r.align_run, Trigger.Request())
                if self.future == 'gone':
                    return Status.FAILURE
                return Status.RUNNING
            if not self.future.done():
                return Status.RUNNING
            res = self.future.result()
            if res is None or not res.success:
                return self.fail(f'visual_align refused: {res.message if res else "no answer"}')
            self.phase, self.since = 'watch', time.monotonic()
            return Status.RUNNING
        if self.phase == 'watch':
            if self.timeout_s is not None and time.monotonic() - self.since > self.timeout_s:
                r.align_stop.call_async(Trigger.Request())
                self.phase = 'done'
                return self.fail(f'no result from visual_align within {self.timeout_s:.0f}s '
                                 f'(last: {r.align_status()}) - align stopped')
            # aligned / failed stay latched: only a result after having been
            # busy is this run's. Until it has been seen busy, nothing counts.
            s = r.align_status()
            done = s == 'aligned' or s.startswith('failed')
            if not done:
                self.busy_seen = True
                self.feedback_message = s
                return Status.RUNNING
            if not self.busy_seen:
                return Status.RUNNING
            if s != 'aligned':
                self.phase = 'done'
                return self.fail(s)
            self.phase, self.took = 'settle', time.monotonic() - self.since
            self.since = time.monotonic()
            return Status.RUNNING
        status = self.settle(self.since)
        if status == Status.SUCCESS:
            (x0, y0, a0), (x1, y1, a1) = self.start_pose, r.pose
            turned = math.degrees(math.atan2(math.sin(a1 - a0), math.cos(a1 - a0)))
            moved = math.hypot(x1 - x0, y1 - y0)
            self.phase = 'done'
            return self.succeed(f'aligned in {self.took:.1f}s, base turned {turned:+.0f} deg, '
                                f'moved {moved:.2f} m')
        return status

    def progress(self):
        r = self.robot
        waited = time.monotonic() - self.since
        if self.phase == 'call':
            return f'/visual_align/run: calling (target "{self.target}")'
        if self.phase == 'watch':
            return (f'/visual_align/status: {r.align_status() or "nothing yet"} '
                    f'(target "{self.target}", {waited:.0f}s)')
        vx, vy, wz = r.twist
        return (f'/mecanum_drive_controller/odometry: vx {vx:+.3f} vy {vy:+.3f} m/s, '
                f'wz {wz:+.3f} rad/s - waiting for the base to stop')

    def terminate(self, new_status):
        if self.interrupted(new_status) and self.phase == 'watch':
            self.robot.align_stop.call_async(Trigger.Request())
            self.log.warn(f'{self.name}: interrupted - align stopped')
        if getattr(self, 'active', False):
            # Done (or stopped): take the prompt away. The detector then stops
            # running the model and only shows the camera picture.
            self.robot.target_pub.publish(String(data=''))
            self.active = False


# The controller's trajectory counts as at its end when its reference is this
# close to the target (rad): it samples the last point exactly.
REFERENCE_AT_TARGET = 1e-3


class ArmPose(Step):
    """Move the arm to a pose in arm_poses.yaml, and wait until it has
    finished: the arm controller says its trajectory has reached the target
    (/arm_controller/controller_state) and every arm joint is within
    arm_tolerance of it. The gripper stays where it is.

    A move takes control as "arm" (like Navigate does as "nav"): while the
    arm is on its way, nothing else - visual_align, a policy, Nav2 - can start,
    and the lock is given back only once the arm has finished. If the arm is
    already there, nothing is sent and no lock is taken. The move is sent on
    /leader/joint_trajectory - the policy's path - so the teleop relay must be
    running. Held where it is if interrupted."""

    def __init__(self, robot, pose, move_s=None, timeout_s=None, service_wait_s=None):
        super().__init__(f'arm to {pose}', robot)
        self.pose = pose
        # move_s: how long the move takes; timeout_s: fail if not there by
        # then (both from mission.yaml unless given here).
        self.times = {'arm_move_s': move_s, 'arm_timeout_s': timeout_s,
                      'service_wait_s': service_wait_s}

    def initialise(self):
        self.phase, self.future, self.since, self.noted = 'check', None, time.monotonic(), 0.0
        self.seen_owner = False         # /control/owner has said "arm" once
        self.release_future = None
        self.feedback_message = ''

    def worst(self, target):
        joints = self.robot.joints
        return max(abs(joints[j] - float(target[j])) for j in ARM_JOINTS)

    def send_to(self, positions):
        """One trajectory point for all the controller's joints, the gripper
        at its current position."""
        msg = JointTrajectory()
        msg.joint_names = ARM_JOINTS + [GRIPPER_JOINT]
        point = JointTrajectoryPoint()
        point.positions = [float(positions[j]) for j in ARM_JOINTS] + [
            float(self.robot.joints.get(GRIPPER_JOINT, 0.0))]
        seconds = self.seconds('arm_move_s')
        point.time_from_start = Duration(sec=int(seconds),
                                         nanosec=int((seconds % 1.0) * 1e9))
        msg.points = [point]
        self.robot.arm_pub.publish(msg)

    def update(self):
        r = self.robot
        target = (r.cfg.get('arm_poses') or {}).get(self.pose)
        if target is None:
            return self.fail(f'no arm pose "{self.pose}" in arm_poses.yaml')
        missing = [j for j in ARM_JOINTS if j not in target]
        if missing:
            return self.fail(f'arm pose "{self.pose}" in arm_poses.yaml lacks {missing}')
        if self.phase == 'release':
            # The lock must be given back before this step ends, or the next
            # one (visual_align, the policy) could ask for it too early.
            if not self.release_future.done():
                return Status.RUNNING
            return self.succeed(f'there after {time.monotonic() - self.since:.1f}s')
        if any(j not in r.joints for j in ARM_JOINTS + [GRIPPER_JOINT]):
            if time.monotonic() - self.since > self.seconds('service_wait_s'):
                return self.fail('no arm joints on /joint_states')
            self.feedback_message = 'waiting for /joint_states'
            return Status.RUNNING
        tolerance = float(r.settings['arm_tolerance'])
        worst = self.worst(target)

        if self.phase == 'check':
            if worst <= tolerance:
                # Said nothing in the log: search_align asks for the same pose
                # several times, and nothing was done.
                self.feedback_message = f'already there (worst joint {worst:.3f} rad)'
                return Status.SUCCESS
            self.phase, self.since = 'acquire', time.monotonic()

        if self.phase == 'acquire':
            if self.future is None:
                req = AcquireControl.Request()
                req.owner = ARM
                req.node = r.nav.get_fully_qualified_name()
                self.future = self.send(r.acquire, req)
                if self.future == 'gone':
                    self.phase = 'done'
                    return Status.FAILURE
                return Status.RUNNING
            if not self.future.done():
                return Status.RUNNING
            res, self.future = self.future.result(), None
            if res is None or not res.success:
                answer = res.message if res else 'no answer'
                self.feedback_message = f'waiting for control: {answer}'
                if time.monotonic() - self.noted > 5.0:
                    self.log.info(f'{self.name}: {self.feedback_message}')
                    self.noted = time.monotonic()
                return Status.RUNNING
            self.phase = 'move'
            self.send_to(target)
            self.since = time.monotonic()
            self.log.info(f'{self.name}: moving on {ARM_TOPIC} '
                          f'({self.seconds("arm_move_s"):g}s, worst joint {worst:.3f} rad)')
            return Status.RUNNING

        # phase 'move'
        if r.owner == ARM:
            self.seen_owner = True
        elif self.seen_owner:
            self.phase = 'done'
            return self.fail(f'control taken by {r.owner or "a force release"}')
        waited = time.monotonic() - self.since
        reference, error = r.ctrl_reference, r.ctrl_error
        if all(j in reference and j in error for j in ARM_JOINTS):
            behind = max(abs(reference[j] - float(target[j])) for j in ARM_JOINTS)
            tracking = max(abs(error[j]) for j in ARM_JOINTS)
            finished = (behind <= REFERENCE_AT_TARGET and tracking <= tolerance
                        and worst <= tolerance)
            detail = (f'trajectory {behind:.3f} rad from the target, tracking error '
                      f'{tracking:.3f} rad, worst joint {worst:.3f} rad')
        else:
            finished = False
            detail = 'no reading yet from /arm_controller/controller_state'
        if finished:
            r.arm_arrived_at = r.now()
            self.release_future = r.release_client.call_async(self.release_request())
            self.phase = 'release'
            self.feedback_message = 'finished - giving control back'
            self.log.info(f'{self.name}: finished after {waited:.1f}s ({detail})')
            return Status.RUNNING
        if waited > self.seconds('arm_timeout_s'):
            r.release(ARM)
            self.phase = 'done'
            return self.fail(f'not finished after {waited:.0f}s: {detail}; tolerance '
                             f'{tolerance} - is teleop_bridges_launch.py running?')
        self.feedback_message = f'{detail}, {waited:.0f}s'
        return Status.RUNNING

    def release_request(self):
        req = ReleaseControl.Request()
        req.owner = ARM
        return req

    def progress(self):
        r = self.robot
        if self.phase == 'acquire':
            return f'/control/acquire: waiting, /control/owner is "{r.owner or "nobody"}"'
        if self.phase == 'release':
            return '/control/release: giving control back'
        if self.phase == 'move':
            return f'/joint_states: {self.feedback_message} (going to "{self.pose}")'
        return f'/joint_states: {self.feedback_message or "reading the arm"}'

    def terminate(self, new_status):
        if not self.interrupted(new_status):
            return
        if self.phase == 'acquire' and self.future not in (None, 'gone') \
                and not self.future.done():
            # A "yes" still on its way must not leave the lock held.
            self.future.add_done_callback(
                lambda f: f.result() is not None and f.result().success
                and self.robot.release(ARM))
        if self.phase in ('move', 'release'):
            if all(j in self.robot.joints for j in ARM_JOINTS):
                self.send_to(self.robot.joints)       # stop where it is
            self.robot.release(ARM)
            self.log.warn(f'{self.name}: interrupted - arm held where it is')


class Look(Step):
    """Look for `target` from where the arm is now, without turning the base:
    SUCCESS as soon as the detector reports it, FAILURE once it has reported
    on look_frames frames (mission.yaml) without finding it. The prompt is
    cleared when it ends, so the detector goes idle. Use it to see whether
    a pose can see the target before spending a turn on it."""

    def __init__(self, robot, target, frames=None, service_wait_s=None):
        super().__init__(f'look for "{target}"', robot)
        self.target = target
        self.frames = frames
        self.times = {'service_wait_s': service_wait_s}

    def initialise(self):
        r = self.robot
        r.target_pub.publish(String(data=self.target))
        self.active = True
        self.seen0, self.hits0, self.since = r.detections_seen, r.detection_hits, time.monotonic()
        self.feedback_message = ''

    def update(self):
        r = self.robot
        frames = r.detections_seen - self.seen0
        limit = int(r.settings['look_frames'] if self.frames is None else self.frames)
        if r.detection_hits > self.hits0 and r.last_hit[0] == self.target:
            return self.succeed(f'seen from here (score {r.last_hit[1]:.2f}, '
                                f'{frames} detector frames)')
        if frames >= limit:
            return self.fail(f'not seen from here ({frames} detector frames)')
        if frames == 0 and time.monotonic() - self.since > self.seconds('service_wait_s'):
            return self.fail('no detections from /sam_detector/detections - is it running?')
        self.feedback_message = f'{frames} of {limit} detector frames, nothing yet'
        return Status.RUNNING

    def progress(self):
        return f'/sam_detector/detections: {self.feedback_message}'

    def terminate(self, new_status):
        if getattr(self, 'active', False):
            self.robot.target_pub.publish(String(data=''))
            self.active = False


def together(name, steps):
    """Run `steps` at the same time. Succeeds once every one has; if one
    fails, the others are stopped and this fails.

        together('drive, arm to ready1',
                 [Navigate(robot, 'pick_area'), ArmPose(robot, 'ready1')])

    A step that has finished is not run again while the others go on."""
    return py_trees.composites.Parallel(
        name, policy=py_trees.common.ParallelPolicy.SuccessOnAll(synchronise=True),
        children=list(steps))


def search_align(robot, target, poses=('ready1', 'ready2', 'ready3'), timeout_s=None):
    """Find `target` from the arm poses, then align to it.

    First, without turning: for each pose, move the arm, Look, and - if the
    target is seen - Align (which then finds it at once). A few seconds per
    pose. Only if no pose sees it from where the base stands, turn: for each
    pose, move the arm and Align, which turns the base looking for the target
    (search_turns in visual_align.yaml). Then the arm goes back to the first
    pose, where the policy starts. timeout_s is each Align's.

        search_align(robot, 'yellow cup lid', timeout_s=60)
    """
    def sequence(name, children):
        return py_trees.composites.Sequence(name, memory=True, children=children)

    seen = [sequence(f'see from {pose}', [ArmPose(robot, pose), Look(robot, target),
                                          Align(robot, target, timeout_s=timeout_s)])
            for pose in poses]
    turned = [sequence(f'turn from {pose}', [ArmPose(robot, pose),
                                             Align(robot, target, timeout_s=timeout_s)])
              for pose in poses]
    find = py_trees.composites.Selector(f'find "{target}"', memory=True, children=[
        py_trees.composites.Selector('without turning', memory=True, children=seen),
        py_trees.composites.Selector('by turning', memory=True, children=turned)])
    return sequence(f'search and align to "{target}"', [find, ArmPose(robot, poses[0])])


class PolicyStep(Step):
    """Run an arm policy through policy_runner until the arm is finished (back
    home, see policy_runner.py). policy_path empty = policy_runner's default.
    Stopped if interrupted."""

    def __init__(self, robot, label, instruction, policy_path='',
                 timeout_s=None, service_wait_s=None):
        super().__init__(f'{label} policy', robot)
        self.instruction = instruction
        self.policy_path = os.path.expanduser(policy_path) if policy_path else ''
        # timeout_s: stop the policy and fail after this long (None = until
        # policy_runner says the arm is finished, or its own run_timeout_s).
        self.timeout_s = timeout_s
        self.times = {'service_wait_s': service_wait_s}

    def initialise(self):
        self.future = None
        self.phase, self.busy_seen, self.since = 'fresh', False, time.monotonic()
        self.feedback_message = ''
        self.log.info(f'{self.name}: "{self.instruction}"')
        for line in policy_info(self.policy_path):
            self.log.info(f'{self.name}: {line}')

    def update(self):
        r = self.robot
        if self.phase == 'fresh':
            # Never start on a picture from before the robot settled: wait for a
            # camera frame that arrives after the base stopped and the arm
            # finished. (Judged by when frames arrive here, not by their header
            # stamps, which are wrong.)
            settled = r.settled_at()
            if settled is None:
                self.feedback_message = 'waiting for the base to be still'
            elif r.camera_at < settled:
                self.feedback_message = 'waiting for a camera frame after the robot settled'
            else:
                waited = time.monotonic() - self.since
                self.log.info(f'{self.name}: waited {waited:.1f}s for the base, the arm and '
                              'a camera frame - starting' if waited >= 0.05 else
                              f'{self.name}: base, arm and camera were already settled - '
                              'starting')
                self.phase, self.since = 'call', time.monotonic()
            if self.phase == 'fresh':
                if self.timeout_s is not None and time.monotonic() - self.since > self.timeout_s:
                    return self.fail(f'no camera frame from after the robot settled within '
                                     f'{self.timeout_s:.0f}s ({self.feedback_message}) - '
                                     'is /image_raw/compressed arriving?')
                return Status.RUNNING
        if self.phase == 'call':
            if self.future is None:
                req = RunPolicy.Request()
                req.policy_path = self.policy_path
                req.instruction = self.instruction
                req.force = False
                self.future = self.send(r.policy_run, req)
                if self.future == 'gone':
                    return Status.FAILURE
                return Status.RUNNING
            if not self.future.done():
                return Status.RUNNING
            res = self.future.result()
            if res is None or not res.success:
                return self.fail(f'policy_runner refused: {res.message if res else "no answer"}')
            self.phase, self.since = 'watch', time.monotonic()
            self.left_home = False
            return Status.RUNNING
        # policy_runner says where the arm is every 0.5 s while it runs; only a
        # reading from this run counts (the topic is latched).
        if (not self.left_home and r.arm_state_at > self.since
                and r.arm_state().startswith('away')):
            self.left_home = True
            self.log.info(f'{self.name}: arm left home after '
                          f'{time.monotonic() - self.since:.1f}s')
        if self.timeout_s is not None and time.monotonic() - self.since > self.timeout_s:
            r.policy_stop.call_async(Trigger.Request())
            self.phase = 'done'
            return self.fail(f'policy ran longer than {self.timeout_s:.0f}s '
                             f'({r.arm_state()}) - policy stopped')
        # starting -> working -> idle; idle after having been busy ends it.
        if r.policy_status() != 'idle':
            self.busy_seen = True
            self.feedback_message = f'{r.policy_status()} {time.monotonic() - self.since:.0f}s'
            return Status.RUNNING
        if self.busy_seen:
            self.phase = 'done'
            return self.succeed(f'arm back home after {time.monotonic() - self.since:.0f}s')
        return Status.RUNNING

    def progress(self):
        r = self.robot
        waited = time.monotonic() - self.since
        if self.phase == 'fresh':
            return f'/image_raw/compressed: {self.feedback_message}'
        if self.phase == 'call':
            return f'/policy_runner/run: calling ("{self.instruction}")'
        # Only the two things that decide the step: is the arm home, is
        # the gripper holding. The full readings: robot.arm_state(),
        # robot.gripper_state().
        arm = r.arm_state().split(':')[0].split(',')[0]
        gripper = r.gripper_state().split(' (')[0]
        return f'arm {arm} | gripper {gripper} | {waited:.0f}s'

    def terminate(self, new_status):
        if self.interrupted(new_status) and self.phase == 'watch':
            self.robot.policy_stop.call_async(Trigger.Request())
            self.log.warn(f'{self.name}: interrupted - policy stopped')


class Holding(py_trees.behaviour.Behaviour):
    """Condition on grasp_monitor: SUCCESS when the gripper holds something
    (holding=True: a pick worked) or, with holding=False, when it no longer
    does (a place let go).

    grasp_monitor only changes its answer once a reading has held for
    stable_s, so right after a policy ends it can still be one step behind a
    gripper that is still closing or opening. This waits until grasp_monitor
    agrees with what the gripper joint reads right now, then judges - it fails
    only if they never agree within holding_timeout_s (mission.yaml)."""

    def __init__(self, robot, name, holding=True, timeout_s=None):
        super().__init__(name)
        self.robot = robot
        self.want = holding
        self.timeout_s = timeout_s
        self.since = time.monotonic()

    def initialise(self):
        self.since = time.monotonic()

    def update(self):
        r, log = self.robot, self.robot.nav.get_logger()
        reads = r.gripper_reads_holding()
        if reads is None or reads != r.is_holding():
            waited = time.monotonic() - self.since
            limit = float(r.settings['holding_timeout_s'] if self.timeout_s is None
                          else self.timeout_s)
            self.feedback_message = (
                'waiting for /joint_states' if reads is None else
                f'the gripper reads {"holding" if reads else "not holding"} but grasp_monitor '
                f'says {r.gripper_state()}')
            if waited > limit:
                log.error(f'{self.name}: no - grasp_monitor did not agree with the gripper '
                          f'within {limit:g}s ({self.feedback_message})')
                return Status.FAILURE
            return Status.RUNNING
        # grasp_state carries the measured values, e.g.
        # "empty - closed on nothing (position -0.0120, effort -1)".
        self.feedback_message = r.gripper_state()
        if r.is_holding() == self.want:
            log.info(f'{self.name}: {self.feedback_message}')
            return Status.SUCCESS
        log.warn(f'{self.name}: no - {self.feedback_message}')
        return Status.FAILURE


def task(name, steps, attempts=1, on_failure=None):
    """One state of a mission: its steps, how many tries, and what to run if
    it still fails.

        task('pick',
             steps=[Align(robot, 'cup'), PolicyStep(robot, 'pick', 'pick it'),
                    Holding(robot, 'grasp succeeded', holding=True)],
             attempts=3,
             on_failure=[Navigate(robot, 'home')])

    The steps run in order; if one fails they start again from the first,
    up to `attempts` tries in all. If every try fails, the `on_failure` steps
    run - any steps: drive somewhere, run a policy, several of them:
      - they succeed    the task counts as done, the mission carries on
      - one fails       the task fails, the mission starts again
    End on_failure with start_again() to always start the mission again
    after it, e.g. on_failure=[Navigate(robot, 'home'), start_again()]."""
    tries = py_trees.decorators.Retry(
        f'{name} ({attempts} tries)',
        py_trees.composites.Sequence(name, memory=True, children=list(steps)),
        num_failures=int(attempts))
    if not on_failure:
        return tries
    return py_trees.composites.Selector(
        f'{name}, or on failure', memory=True, children=[
            tries,
            py_trees.composites.Sequence(f'{name} failed', memory=True,
                                         children=list(on_failure)),
        ])


def start_again(reason='start the mission again'):
    """A step that always fails: put it last in on_failure to make the
    mission start again from its first task after the recovery."""
    return py_trees.behaviours.Failure(reason)


def mission(name, tasks, restarts=2):
    """The tasks in order. If one fails (after its own on_failure steps), the
    mission starts again from the first task - up to `restarts` times, then
    it fails."""
    return py_trees.decorators.Retry(
        f'{name} (restarts: {restarts})',
        py_trees.composites.Sequence(name, memory=True, children=list(tasks)),
        num_failures=int(restarts) + 1)


def _as_one(steps, name):
    """A list of steps as one memory Sequence; a single step as itself."""
    if isinstance(steps, (list, tuple)):
        return py_trees.composites.Sequence(name, memory=True, children=list(steps))
    return steps


def on_failure(steps, then, name=None):
    """Run `steps`; if one of them fails, run `then` - whatever the mission
    wants to happen next after that failure (py_trees' Selector).

        on_failure(Align(robot, 'cup'), then=Navigate(robot, 'home'))
        on_failure(Align(robot, 'cup'),
                   then=[Navigate(robot, 'pick_area'), Align(robot, 'cup')])

    `steps` and `then` are each one step or a list of steps. Succeeds if
    `steps` did, or else if `then` did; fails only if both failed. Put a new
    step object in `then` - py_trees allows each object only once in a tree.
    Wrap it in attempts() to repeat the whole thing."""
    first = _as_one(steps, 'try')
    return py_trees.composites.Selector(
        name or f'{first.name}, on failure', memory=True,
        children=[first, _as_one(then, 'on failure')])


def attempts(name, children, times):
    """Run `children` in order, and start them again from the first if any of
    them fails - up to `times` failures (py_trees' Retry over a memory
    Sequence). This is how a step that can genuinely fail gets another go:
    a pick that closed on nothing aligns and picks again."""
    return py_trees.decorators.Retry(
        name, py_trees.composites.Sequence('attempt', memory=True, children=children),
        num_failures=int(times))
