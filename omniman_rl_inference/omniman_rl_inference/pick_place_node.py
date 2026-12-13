"""Pick and place in steps, with a pause between them, using the approach policy.

    ~/place (PointStamped)  optional: where to put the cube (x, y), else 10 cm ahead of it
    ~/enable (SetBool)      true starts a pick and place, false stops it

The approach policy (policy_node, a pose tracker trained with RL) moves the gripper to one
waypoint at a time. This node gives the waypoints and opens and closes the gripper:

  home      go to the home pose, wait
  detect    look for the cube with the camera once (aruco_object ~/redetect), wait
  pregrasp  behind the cube along the gripper axis, a little higher, wait
  grasp     straight forward: the finger pads around the cube, wait
  close     close the gripper, wait; if it closed on nothing: open, back to home, try again
  lift      straight up, wait
  place     the spot given with ~/place, wait
  release   open the gripper, wait
  retreat   straight up, done

Every move is finished (position and angle within tolerance for settle_time) before the pause
starts, and the pauses are parameters. The cube is assumed not to move between detect and close.
"""

from __future__ import annotations

import math
import os

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from control_msgs.action import GripperCommand
from geometry_msgs.msg import PointStamped, PoseStamped
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger
from tf2_ros import Buffer, TransformListener

from omniman_rl_inference import waypoints as wp

MOVES = ("pregrasp", "grasp", "lift", "place", "retreat")


class PickPlaceNode(Node):
    def __init__(self):
        super().__init__("pick_place")
        self.p = {}

        def p(name, default):
            self.declare_parameter(name, default)
            self.p[name] = self.get_parameter(name).value

        p("policy", "/approach_policy")
        p("object_topic", "/pick_place/object")
        p("redetect_service", "/aruco_object/redetect")
        p("joint_states_topic", "/joint_states")
        p("gripper_action", "/gripper_controller/gripper_cmd")
        p("gripper_joint", "gripper_prismatic_joint")
        p("gripper_open", 0.019)
        p("gripper_closed", -0.010)
        p("gripper_effort", 1.0)
        p("holding_band", [0.009, 0.0165])  # m, gripper opening while it holds the cube
        p("base_frame", "base_link")
        p("ee_frame", "ee_link")
        # home pose of the arm as an ee_link pose: x y z qx qy qz qw
        p("home_pose", [0.1861, 0.0046, 0.2607, -0.0572, 0.9134, 0.0083, 0.4029])
        p("pregrasp_distance", 0.08)  # m behind the grasp point along the gripper axis
        p("grasp_height_offset", 0.012)  # m above the cube centre, fingers clear the table
        p("lift_height", 0.06)  # m straight up after closing
        p("place_height", 0.02)  # m above the table for the release (cube centre + this)
        p("retreat_height", 0.06)  # m straight up after the release
        p("max_cube_x", 1.0)  # m, no limit (trained on 0.22 to 0.28)
        p("default_ahead", 0.10)  # m, the place spot when ~/place was not set
        p("place_ahead", [0.07, 0.13])  # m, the place spot is this far further out than the cube
        p("place_spread", 0.04)  # m, and at most this far to the side of it
        p("min_cube_x", 0.0)  # m, no limit
        p("max_cube_y", 1.0)  # m, either side, no limit
        p("max_place_y", 1.0)  # m, either side, no limit
        p("max_cube_yaw", 0.09)  # rad, the cube must stand straight (about 5 degrees)
        p("gripper_yaw", 0.0)  # rad, the cube stands straight, so the gripper points straight
        p("pitch_fraction", 0.5)  # 0 = flattest gripper the arm reaches here, 1 = steepest
        p("tolerance", 0.012)  # m, a waypoint counts as reached
        p("angle_tolerance", 0.30)  # rad, lift, place and retreat
        p("align_tolerance", 0.006)  # m, pregrasp and grasp: the gripper must be this close
        p("align_angle_tolerance", 0.17)  # rad (10 deg), pregrasp and grasp
        p("settle_time", 0.6)  # s within tolerance before the pause starts
        # pauses, s
        p("wait_home", 1.5)
        p("wait_detect", 3.0)
        p("wait_pregrasp", 1.5)
        p("wait_grasp", 1.5)
        p("wait_close", 2.0)
        p("wait_lift", 1.5)
        p("wait_place", 1.5)
        p("wait_release", 2.0)
        # approach_settings.yaml: the numbers the policy was trained with (pitch table, grasp
        # height, place spot). A bare name is looked for in this package's config folder. Empty
        # keeps the numbers of this file, which are those of the first policy (approach_policy)
        p("settings_file", "")
        p("max_tries", 3)  # grasp attempts before giving up
        p("move_timeout", 25.0)  # s per move

        self._load_settings()
        self.base_frame, self.ee_frame = self.p["base_frame"], self.p["ee_frame"]
        self.object = None
        self.object_yaw = 0.0
        self.place = None
        self.gripper_pos = None
        self.policy_state = ""
        self.phase = "idle"
        self.phase_start = None
        self.pause_start = None
        self.reached_since = None
        self.reached = False
        self.tries = 0
        self.waypoints: dict[str, tuple] = {}
        self.goal = None  # (position, quaternion) the policy is working on

        policy = self.p["policy"]
        self.target_pub = self.create_publisher(PoseStamped, f"{policy}/target", 10)
        self.policy_enable = self.create_client(SetBool, f"{policy}/enable")
        self.redetect = self.create_client(Trigger, self.p["redetect_service"])
        self.gripper = ActionClient(self, GripperCommand, self.p["gripper_action"])
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(PoseStamped, self.p["object_topic"], self._on_object, 10)
        self.create_subscription(PointStamped, "~/place", self._on_place, 10)
        self.create_subscription(JointState, self.p["joint_states_topic"], self._on_joints, 10)
        self.create_subscription(String, f"{policy}/state", self._on_policy_state, 10)
        self.create_service(SetBool, "~/enable", self._on_enable)
        self.state_pub = self.create_publisher(String, "~/state", 10)
        self.create_timer(1.0 / 30.0, self._on_timer)
        self.get_logger().info("set ~/place, then call ~/enable true to pick and place the cube")

    def _load_settings(self):
        """Take the trained numbers from the settings file, if one is named."""
        self.place_x_range = None
        name = str(self.p["settings_file"])
        if not name:
            return
        path = name
        if not os.path.isabs(name):
            share = get_package_share_directory("omniman_rl_inference")
            path = os.path.join(share, "config", name)
        s = wp.load_settings(path)
        self.p["grasp_height_offset"] = float(s["grasp_height_offset"])
        self.p["place_ahead"] = [float(v) for v in s["place_ahead"]]
        self.p["place_spread"] = float(s["place_spread"])
        self.p["default_ahead"] = float(np.mean(s["place_ahead"]))
        self.p["home_pose"] = [float(v) for v in s["home_ee_pose"]]
        self.place_x_range = [float(v) for v in s["place_x_range"]]
        self.get_logger().info(f"settings from {path}")

    # -- inputs ---------------------------------------------------------------------------

    def _on_object(self, msg: PoseStamped):
        p, q = msg.pose.position, msg.pose.orientation
        self.object = np.array([p.x, p.y, p.z])
        self.object_yaw = wp.yaw_of_quat((q.x, q.y, q.z, q.w))

    def _on_place(self, msg: PointStamped):
        if msg.header.frame_id and msg.header.frame_id != self.base_frame:
            self.get_logger().warn(f"place must be in {self.base_frame}")
            return
        if not (0.0 <= msg.point.x <= 1.0 and abs(msg.point.y) <= self.p["max_place_y"]):
            self.get_logger().warn(
                f"place spot x {msg.point.x:.2f} y {msg.point.y:+.2f} is out of range "
                f"(x 0 to 1, y within {self.p['max_place_y']}), ignored"
            )
            return
        self.place = np.array([msg.point.x, msg.point.y])
        self.get_logger().info(f"place spot {np.round(self.place, 3).tolist()}")

    def _on_joints(self, msg: JointState):
        name = self.p["gripper_joint"]
        if name in msg.name:
            self.gripper_pos = msg.position[msg.name.index(name)]

    def _on_policy_state(self, msg: String):
        self.policy_state = msg.data

    def _on_enable(self, request: SetBool.Request, response: SetBool.Response):
        if not request.data:
            self._finish("stopped")
            response.success, response.message = True, "stopped, the arm holds its position"
            return response
        if self.phase != "idle":
            response.success, response.message = True, f"already running ({self.phase})"
            return response
        self.tries = 1
        self._set_phase("home")
        response.success, response.message = True, "starting: going to the home pose"
        return response

    # -- helpers --------------------------------------------------------------------------

    def _elapsed(self, since) -> float:
        return (self.get_clock().now() - since).nanoseconds * 1e-9

    def _set_phase(self, phase: str):
        extra = f" (try {self.tries})" if phase == "home" else ""
        self.get_logger().info(f"phase: {phase}{extra}")
        self.phase = phase
        self.phase_start = self.get_clock().now()
        self.reached_since = None
        self.reached = False
        if phase == "home":
            self._send_gripper(self.p["gripper_open"])
            home = np.array(self.p["home_pose"], dtype=float)
            self._publish_goal(home[:3], home[3:])
            self.policy_state = ""
            self._call(self.policy_enable, SetBool.Request(data=True))
        elif phase == "detect":
            self._call(self.redetect, Trigger.Request())
        elif phase in MOVES:
            position, quat = self.waypoints[phase]
            self._publish_goal(position, quat)
        elif phase == "close":
            self._send_gripper(self.p["gripper_closed"])
        elif phase == "release":
            self._send_gripper(self.p["gripper_open"])

    def _publish_goal(self, position, quat):
        self.goal = (np.asarray(position, float), np.asarray(quat, float))
        msg = PoseStamped()
        msg.header.frame_id = self.base_frame
        msg.header.stamp = self.get_clock().now().to_msg()
        pos = msg.pose.position
        pos.x, pos.y, pos.z = (float(v) for v in position)
        q = msg.pose.orientation
        q.x, q.y, q.z, q.w = (float(v) for v in quat)
        self.target_pub.publish(msg)

    def _call(self, client, request):
        if not client.service_is_ready():
            self.get_logger().error(f"{client.srv_name} is not available")
            return
        client.call_async(request)

    def _send_gripper(self, position: float):
        if not self.gripper.server_is_ready():
            self.get_logger().error("gripper action server is not available")
            return
        goal = GripperCommand.Goal()
        goal.command.position = float(position)
        goal.command.max_effort = float(self.p["gripper_effort"])
        self.gripper.send_goal_async(goal)

    def _ee_pose(self):
        try:
            t = self.tf_buffer.lookup_transform(self.base_frame, self.ee_frame, Time())
        except Exception:  # tf2 raises several exception types
            return None
        tr, r = t.transform.translation, t.transform.rotation
        return np.array([tr.x, tr.y, tr.z]), np.array([r.x, r.y, r.z, r.w])

    def _at_goal(self) -> bool:
        """The gripper has been at the goal for settle_time."""
        pose = self._ee_pose()
        ok = False
        if pose is not None and self.goal is not None:
            careful = self.phase in ("pregrasp", "grasp")  # the cube has 4 mm of room per side
            tol = self.p["align_tolerance"] if careful else self.p["tolerance"]
            angle_tol = self.p["align_angle_tolerance"] if careful else self.p["angle_tolerance"]
            ok = (
                np.linalg.norm(pose[0] - self.goal[0]) <= tol
                and wp.angle_between(pose[1], self.goal[1]) <= angle_tol
            )
        if not ok:
            self.reached_since = None
            return False
        if self.reached_since is None:
            self.reached_since = self.get_clock().now()
        return self._elapsed(self.reached_since) >= self.p["settle_time"]

    def _error_text(self) -> str:
        pose = self._ee_pose()
        if pose is None or self.goal is None:
            return "no ee pose"
        err = pose[0] - self.goal[0]
        angle = math.degrees(wp.angle_between(pose[1], self.goal[1]))
        mm = np.round(err * 1000).astype(int).tolist()
        return f"position error {mm} mm, angle error {angle:.1f} deg"

    def _holding(self) -> bool:
        low, high = self.p["holding_band"]
        return self.gripper_pos is not None and low < self.gripper_pos < high

    def _plan(self):
        """Waypoints from the cube position, once, after the camera has looked."""
        cube = self.object.copy()
        grasp_point = cube + [0.0, 0.0, self.p["grasp_height_offset"]]
        pitch = wp.pitch_for(cube[0], self.p["pitch_fraction"])
        yaw = float(self.p["gripper_yaw"])
        up = np.array([0.0, 0.0, 1.0])
        back = self.p["pregrasp_distance"] * wp.pregrasp_scale(cube[0])
        # without ~/place the cube is put down straight ahead of where it stood
        step = self.p["default_ahead"]
        if self.place_x_range is not None and cube[0] + step > self.place_x_range[1]:
            step = -step  # too far out for the arm: put it down behind the cube
        place_xy = self.place if self.place is not None else cube[:2] + [step, 0.0]
        place_point = np.array([place_xy[0], place_xy[1], cube[2] + self.p["place_height"]])
        place_pitch = wp.pitch_for(place_point[0], self.p["pitch_fraction"])
        self.waypoints = {
            "pregrasp": wp.waypoint(grasp_point, pitch, yaw, back=back),
            "grasp": wp.waypoint(grasp_point, pitch, yaw),
            "lift": wp.waypoint(grasp_point + up * self.p["lift_height"], pitch, yaw),
            "place": wp.waypoint(place_point, place_pitch, yaw),
            "retreat": wp.waypoint(
                place_point + up * self.p["retreat_height"], place_pitch, yaw
            ),
        }
        self.get_logger().info(
            f"cube {np.round(cube, 3).tolist()}, gripper yaw {math.degrees(yaw):.0f} deg, "
            f"pitch {math.degrees(pitch):.0f} deg"
        )

    def _cube_problem(self) -> str:
        """Why this cube cannot be picked, or an empty string."""
        x, y = float(self.object[0]), float(self.object[1])
        yaw = wp.wrap_cube_yaw(self.object_yaw)
        if x < self.p["min_cube_x"]:
            return f"the cube is too close to the base (x {x:.2f} m, min {self.p['min_cube_x']} m)"
        if x > self.p["max_cube_x"]:
            return f"the cube is too far away (x {x:.2f} m, max {self.p['max_cube_x']} m)"
        if self.place is not None:
            ahead = float(self.place[0]) - x
            low, high = self.p["place_ahead"]
            side = float(self.place[1]) - y
            behind_ok = self.place_x_range is not None
            px = float(self.place[0])
            if behind_ok and not (self.place_x_range[0] <= px <= self.place_x_range[1]):
                return (
                    f"the place spot x {px:.2f} m is out of reach: it must be "
                    f"between {self.place_x_range[0]} and {self.place_x_range[1]} m"
                )
            if not (low <= abs(ahead) <= high) or (ahead < 0 and not behind_ok) or (
                abs(side) > self.p["place_spread"]
            ):
                return (
                    f"the place spot must be {low} to {high} m further out"
                    f"{' (or nearer)' if behind_ok else ''} than the cube and "
                    f"within {self.p['place_spread']} m sideways (the open fingers would hit "
                    f"the cube beside it); now {ahead:+.2f} m ahead, {side:+.2f} m sideways"
                )
        if abs(y) > self.p["max_cube_y"]:
            return f"the cube is too far to the side (y {y:+.2f} m, max {self.p['max_cube_y']} m)"
        if abs(yaw) > self.p["max_cube_yaw"]:
            return f"the cube is turned {math.degrees(yaw):+.0f} degrees: please set it straight"
        return ""

    def _abort(self, reason: str):
        """Stop without trying again: another attempt would not change anything."""
        self.get_logger().error(f"not picking: {reason}")
        self._send_gripper(self.p["gripper_open"])
        self._finish("stopped")

    def _finish(self, reason: str):
        if self.phase != "idle" and reason != "done":
            self.get_logger().warn(f"pick and place {reason} in phase {self.phase}")
        self._call(self.policy_enable, SetBool.Request(data=False))
        self.phase = "idle"

    def _fail(self, reason: str):
        self.get_logger().warn(f"{self.phase} failed: {reason}")
        if self.tries >= int(self.p["max_tries"]):
            self._send_gripper(self.p["gripper_open"])
            self._finish(f"gave up after {self.tries} tries")
            return
        self.tries += 1
        self._set_phase("home")  # open the gripper, go home, look again, try again

    # -- sequence -------------------------------------------------------------------------

    def _on_timer(self):
        self.state_pub.publish(String(data=self.phase))
        if self.phase == "idle":
            return
        t = self._elapsed(self.phase_start)
        if self.phase in MOVES and not self.reached and t > self.p["move_timeout"]:
            self._fail(f"did not reach the waypoint in time ({self._error_text()})")
            return

        if self.phase == "home":
            if self.policy_state == "running" and t > 1.0 and self._at_goal():
                if self._elapsed(self.reached_since) >= self.p["wait_home"]:
                    self._set_phase("detect")
            elif t > 3 * self.p["move_timeout"]:
                self._fail("the arm did not reach the home pose")
        elif self.phase == "detect":
            if t >= self.p["wait_detect"]:
                if self.object is None:
                    self._fail("no cube position")
                    return
                problem = self._cube_problem()
                if problem:
                    self._abort(problem)
                    return
                self._plan()
                self._set_phase("pregrasp")
        elif self.phase in MOVES:
            if not self.reached and self._at_goal():
                self.reached = True
                self.pause_start = self.get_clock().now()
                self.get_logger().info(f"{self.phase}: reached")
            if self.reached and self._elapsed(self.pause_start) >= self.p.get(
                f"wait_{self.phase}", 0.0
            ):
                self._after_move()
        elif self.phase == "close":
            if t >= self.p["wait_close"]:
                if self._holding():
                    self._set_phase("lift")
                else:
                    self._fail(f"the gripper closed on nothing ({self.gripper_pos})")
        elif self.phase == "release":
            if t >= self.p["wait_release"]:
                self._set_phase("retreat")

    def _after_move(self):
        if self.phase == "pregrasp":
            self._set_phase("grasp")
        elif self.phase == "grasp":
            self._set_phase("close")
        elif self.phase == "lift":
            if self._holding():
                self._set_phase("place")
            else:
                self._fail("the cube is not in the gripper")
        elif self.phase == "place":
            self._set_phase("release")
        elif self.phase == "retreat":
            self.get_logger().info("pick and place done")
            self._finish("done")


def main():
    rclpy.init()
    node = PickPlaceNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
