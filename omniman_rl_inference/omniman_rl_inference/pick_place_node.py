"""Pick and place with the trained policies: lift the cube, carry it to a spot, release, retreat.

    ~/place (PointStamped)  where to put the cube (x, y; z is ignored, it goes back on the table)
    ~/enable (SetBool)      true starts a pick and place, false aborts it

Phases, each with a timeout:
  lift     lift policy, goal lift_height above the cube              until the cube is there
  carry    lift policy, goal place_height above the table at ~/place until the cube is there
  release  lift policy off, gripper open
  retreat  reach policy, gripper retreat_height straight up          until it is there
Goals are clipped to the area the lift policy was trained on. The cube position comes from
aruco_object_node, which follows the gripper while the cube is held.
"""

from __future__ import annotations

import json

import numpy as np
import rclpy
from control_msgs.action import GripperCommand
from geometry_msgs.msg import PointStamped, PoseStamped
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import String
from std_srvs.srv import SetBool
from tf2_ros import Buffer, TransformListener


class PickPlaceNode(Node):
    def __init__(self):
        super().__init__("pick_place")
        p = self.declare_parameter
        p("lift_policy", "/lift_policy")
        p("reach_policy", "/reach_policy")
        p("lift_policy_path", "")  # for the trained goal area
        p("reach_policy_path", "")
        p("object_topic", "/lift_policy/object")
        p("gripper_action", "/gripper_controller/gripper_cmd")
        p("gripper_open", 0.019)
        p("base_frame", "base_link")
        p("ee_frame", "ee_link")
        p("lift_height", 0.06)  # m above the cube's start
        p("place_height", 0.045)  # m above the cube's start height, released from there
        p("retreat_height", 0.08)  # m straight up after the release
        p("tolerance", 0.02)  # m, goal reached
        p("settle_time", 0.5)  # s within tolerance before the next phase
        p("release_time", 1.0)  # s for the gripper to open
        p("phase_timeout", 20.0)  # s

        def param(name):
            return self.get_parameter(name).value

        self.base_frame = param("base_frame")
        self.ee_frame = param("ee_frame")
        self.lift_height = float(param("lift_height"))
        self.place_height = float(param("place_height"))
        self.retreat_height = float(param("retreat_height"))
        self.tolerance = float(param("tolerance"))
        self.settle_time = float(param("settle_time"))
        self.release_time = float(param("release_time"))
        self.timeout = float(param("phase_timeout"))
        self.gripper_open = float(param("gripper_open"))
        self.lift_box = self._target_box(param("lift_policy_path"))
        self.reach_box = self._target_box(param("reach_policy_path"))

        self.object = None
        self.place = None
        self.phase = "idle"
        self.phase_start = None
        self.settled_since = None
        self.cube_start = None
        self.goal = None

        lift, reach = param("lift_policy"), param("reach_policy")
        self.lift_target = self.create_publisher(PointStamped, f"{lift}/target", 10)
        self.reach_target = self.create_publisher(PointStamped, f"{reach}/target", 10)
        self.lift_enable = self.create_client(SetBool, f"{lift}/enable")
        self.reach_enable = self.create_client(SetBool, f"{reach}/enable")
        self.gripper = ActionClient(self, GripperCommand, param("gripper_action"))
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(PoseStamped, param("object_topic"), self._on_object, 10)
        self.create_subscription(PointStamped, "~/place", self._on_place, 10)
        self.create_service(SetBool, "~/enable", self._on_enable)
        self.state_pub = self.create_publisher(String, "~/state", 10)
        self.create_timer(1.0 / 30.0, self._on_timer)
        self.get_logger().info("set ~/place, then call ~/enable true to pick and place the cube")

    @staticmethod
    def _target_box(path: str):
        if not path:
            return None
        spec = json.loads(str(np.load(path)["spec"]))
        target = spec["inputs"]["target"]
        return np.array(target["min"]), np.array(target["max"])

    # -- inputs ---------------------------------------------------------------------------

    def _on_object(self, msg: PoseStamped):
        p = msg.pose.position
        self.object = np.array([p.x, p.y, p.z])

    def _on_place(self, msg: PointStamped):
        if msg.header.frame_id and msg.header.frame_id != self.base_frame:
            self.get_logger().warn(f"place must be in {self.base_frame}")
            return
        self.place = np.array([msg.point.x, msg.point.y, msg.point.z])
        self.get_logger().info(f"place spot {np.round(self.place[:2], 3).tolist()}")
        if self.phase in ("lift", "carry"):
            self._send_carry_goal(publish=self.phase == "carry")

    def _on_enable(self, request: SetBool.Request, response: SetBool.Response):
        if not request.data:
            self._abort("stopped")
            response.success, response.message = True, "stopped, the arm holds its position"
            return response
        if self.phase != "idle":
            response.success, response.message = True, f"already running ({self.phase})"
            return response
        if self.object is None or self.place is None:
            response.success = False
            response.message = "need the cube (ArUco marker) and a place spot first"
            return response
        self.cube_start = self.object.copy()
        self.goal = self._clip(self.cube_start + [0.0, 0.0, self.lift_height], self.lift_box)
        self._publish(self.lift_target, self.goal)
        self._call(self.lift_enable, True)
        self._set_phase("lift")
        response.success, response.message = True, "picking the cube"
        return response

    # -- helpers --------------------------------------------------------------------------

    @staticmethod
    def _clip(point, box):
        point = np.asarray(point, dtype=float)
        return point if box is None else np.clip(point, box[0], box[1])

    def _publish(self, publisher, point):
        msg = PointStamped()
        msg.header.frame_id = self.base_frame
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.point.x, msg.point.y, msg.point.z = (float(v) for v in point)
        publisher.publish(msg)

    def _call(self, client, value: bool):
        if not client.service_is_ready():
            self.get_logger().error(f"{client.srv_name} is not available")
            return
        client.call_async(SetBool.Request(data=value))

    def _set_phase(self, phase: str):
        self.get_logger().info(f"phase: {phase}")
        self.phase = phase
        self.phase_start = self.get_clock().now()
        self.settled_since = None

    def _elapsed(self, since) -> float:
        return (self.get_clock().now() - since).nanoseconds * 1e-9

    def _settled(self, position) -> bool:
        """position within tolerance of the goal for settle_time."""
        if position is None or np.linalg.norm(position - self.goal) > self.tolerance:
            self.settled_since = None
            return False
        if self.settled_since is None:
            self.settled_since = self.get_clock().now()
        return self._elapsed(self.settled_since) >= self.settle_time

    def _ee_position(self):
        try:
            t = self.tf_buffer.lookup_transform(self.base_frame, self.ee_frame, Time())
        except Exception:  # tf2 raises several exception types
            return None
        tr = t.transform.translation
        return np.array([tr.x, tr.y, tr.z])

    def _send_carry_goal(self, publish: bool = True):
        place = [self.place[0], self.place[1], self.cube_start[2] + self.place_height]
        self.goal = self._clip(place, self.lift_box)
        if publish:
            self._publish(self.lift_target, self.goal)

    def _abort(self, reason: str):
        if self.phase != "idle":
            self.get_logger().warn(f"pick and place {reason} in phase {self.phase}")
        self._call(self.lift_enable, False)
        self._call(self.reach_enable, False)
        self._set_phase("idle")

    # -- sequence -------------------------------------------------------------------------

    def _on_timer(self):
        self.state_pub.publish(String(data=self.phase))
        if self.phase == "idle":
            return
        if self._elapsed(self.phase_start) > self.timeout:
            self._abort("timed out")
            return
        if self.phase == "lift" and self._settled(self.object):
            self._send_carry_goal()
            self._set_phase("carry")
        elif self.phase == "carry" and self._settled(self.object):
            self._call(self.lift_enable, False)
            goal = GripperCommand.Goal()
            goal.command.position = self.gripper_open
            self.gripper.send_goal_async(goal)
            self._set_phase("release")
        elif self.phase == "release" and self._elapsed(self.phase_start) >= self.release_time:
            ee = self._ee_position()
            if ee is None:
                self._abort(f"cannot find {self.ee_frame}")
                return
            self.goal = self._clip(ee + [0.0, 0.0, self.retreat_height], self.reach_box)
            self._publish(self.reach_target, self.goal)
            self._call(self.reach_enable, True)
            self._set_phase("retreat")
        elif self.phase == "retreat" and (
            self._settled(self._ee_position()) or self._elapsed(self.phase_start) > 5.0
        ):
            self._call(self.reach_enable, False)
            self.get_logger().info("pick and place done")
            self._set_phase("idle")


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
