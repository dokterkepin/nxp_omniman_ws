"""Tracks the cube for the lift policy from the ArUco marker on its top face.

    /aruco_detections ─► cube centre and yaw in base_link ─► /lift_policy/object (PoseStamped)

The marker sits in the middle of the top face, so the cube centre is half a cube below the marker,
along the marker's z axis. The camera is on the wrist, so the marker is hidden when the gripper
is right above or around the cube. Then:
  * gripper holding (gripper joint between holding_min and holding_max, and the grasp point at
    the cube): the cube moves with the gripper, its pose is kept relative to grasp_frame.
  * otherwise: the cube has not moved, its last pose is kept.
The camera is only needed once: after `samples` detections the position is locked and later
detections are ignored (latch). Call ~/redetect to look again, e.g. after moving the cube.
The cube is also drawn in RViz on /reach_target_marker (blue seen, teal locked, yellow hidden,
purple held).
"""

from collections import deque

import numpy as np
import rclpy
import tf2_geometry_msgs  # noqa: F401  (registers PoseStamped for tf2)
from aruco_opencv_msgs.msg import ArucoDetection
from geometry_msgs.msg import PoseStamped
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker, MarkerArray


def quat_to_matrix(q) -> np.ndarray:
    x, y, z, w = q
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )


def matrix_to_quat(m: np.ndarray) -> np.ndarray:
    w = np.sqrt(max(0.0, 1.0 + m[0, 0] + m[1, 1] + m[2, 2])) / 2.0
    x = np.copysign(np.sqrt(max(0.0, 1.0 + m[0, 0] - m[1, 1] - m[2, 2])) / 2.0, m[2, 1] - m[1, 2])
    y = np.copysign(np.sqrt(max(0.0, 1.0 - m[0, 0] + m[1, 1] - m[2, 2])) / 2.0, m[0, 2] - m[2, 0])
    z = np.copysign(np.sqrt(max(0.0, 1.0 - m[0, 0] - m[1, 1] + m[2, 2])) / 2.0, m[1, 0] - m[0, 1])
    return np.array([x, y, z, w])


class ArucoObjectNode(Node):
    def __init__(self):
        super().__init__("aruco_object")
        p = self.declare_parameter
        p("detections_topic", "/aruco_detections")
        p("object_topic", "/lift_policy/object")
        p("marker_id", 0)
        p("cube_size", 0.05)  # m, marker in the middle of the top face
        p("samples", 3)  # detections averaged (median) for the position
        p("lost_after", 0.3)  # s without the marker before it counts as hidden
        p("base_frame", "base_link")
        p("grasp_frame", "ee_link")
        p("grasp_offset", 0.02)  # m along grasp_frame z: point between the finger pads
        p("attach_distance", 0.035)  # m, grasp point this close to the cube can be holding it
        p("gripper_joint", "gripper_prismatic_joint")
        # gripper joint while it holds the 5 cm cube: open is 0.019, empty and closed -0.010
        p("holding_min", 0.0)
        p("holding_max", 0.016)
        p("holding_time", 0.3)  # s the gripper must stay in that range (not just pass through it)
        p("rate", 30.0)
        p("joint_states_topic", "/joint_states")
        p("latch", True)  # lock the position after `samples` detections

        def param(name):
            return self.get_parameter(name).value

        self.marker_id = int(param("marker_id"))
        self.half = float(param("cube_size")) / 2.0
        self.cube_size = float(param("cube_size"))
        self.lost_after = float(param("lost_after"))
        self.base_frame = param("base_frame")
        self.grasp_frame = param("grasp_frame")
        self.grasp_offset = float(param("grasp_offset"))
        self.attach_distance = float(param("attach_distance"))
        self.gripper_joint = param("gripper_joint")
        self.holding = (float(param("holding_min")), float(param("holding_max")))
        self.holding_time = float(param("holding_time"))
        self.in_band_since = None  # when the gripper joint entered the holding range
        self.before_attach = None  # cube pose before the gripper took it

        self.positions = deque(maxlen=int(param("samples")))
        self.position = None  # cube centre in base_frame
        self.rotation = None  # cube rotation matrix in base_frame
        self.seen_stamp = None
        self.gripper = None
        self.attached = None  # (position, rotation) of the cube in grasp_frame
        self.mode = "unknown"
        self.latch = bool(param("latch"))
        self.locked = False

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(ArucoDetection, param("detections_topic"), self._on_detection, 10)
        self.create_subscription(JointState, param("joint_states_topic"), self._on_joints, 10)
        self.create_service(Trigger, "~/redetect", self._on_redetect)
        self.pub = self.create_publisher(PoseStamped, param("object_topic"), 10)
        self.marker_pub = self.create_publisher(MarkerArray, "/reach_target_marker", 10)
        self.create_timer(1.0 / float(param("rate")), self._on_timer)
        self.get_logger().info(f"waiting for ArUco marker id {self.marker_id} on the cube")

    # -- inputs ---------------------------------------------------------------------------

    def _on_joints(self, msg: JointState):
        if self.gripper_joint in msg.name:
            self.gripper = msg.position[msg.name.index(self.gripper_joint)]
            in_band = self.holding[0] < self.gripper < self.holding[1]
            if not in_band:
                self.in_band_since = None
            elif self.in_band_since is None:
                self.in_band_since = self.get_clock().now()

    def _on_redetect(self, request, response):
        self.locked = False
        self.positions.clear()
        self.attached = None
        self.seen_stamp = None
        response.success, response.message = True, "looking for the marker again"
        self.get_logger().info(response.message)
        return response

    def _on_detection(self, msg: ArucoDetection):
        if self.locked:
            return
        marker = next((m for m in msg.markers if m.marker_id == self.marker_id), None)
        if marker is None:
            return
        pose = PoseStamped(header=msg.header, pose=marker.pose)
        pose.header.stamp = Time().to_msg()  # latest TF, the camera stamps can lag
        try:
            pose = self.tf_buffer.transform(pose, self.base_frame, timeout=Duration(seconds=0.1))
        except Exception as exc:  # tf2 raises several exception types
            self.get_logger().warn(f"cannot transform marker: {exc}", throttle_duration_sec=2.0)
            return
        if self.seen_stamp is None or self._age(self.seen_stamp) > self.lost_after:
            self.positions.clear()  # seen again after a gap: old samples are stale
        o = pose.pose.orientation
        rotation = quat_to_matrix([o.x, o.y, o.z, o.w])
        p = pose.pose.position
        # marker z points out of the top face: the centre is half a cube below it
        self.positions.append(np.array([p.x, p.y, p.z]) - rotation[:, 2] * self.half)
        self.position = np.median(np.array(self.positions), axis=0)
        self.rotation = rotation
        self.seen_stamp = self.get_clock().now()
        self.attached = None
        if self.latch and len(self.positions) == self.positions.maxlen:
            self.locked = True
            self.get_logger().info(
                f"cube position locked at {np.round(self.position, 3).tolist()} "
                "(call ~/redetect to look again)"
            )

    # -- tracking -------------------------------------------------------------------------

    def _grasp_pose(self):
        try:
            t = self.tf_buffer.lookup_transform(self.base_frame, self.grasp_frame, Time())
        except Exception:  # tf2 raises several exception types
            return None
        r = t.transform.rotation
        rotation = quat_to_matrix([r.x, r.y, r.z, r.w])
        tr = t.transform.translation
        point = np.array([tr.x, tr.y, tr.z]) + rotation[:, 2] * self.grasp_offset
        return point, rotation

    def _update_hidden(self):
        """Marker hidden: keep the cube where it was, or move it with the gripper."""
        grasp = self._grasp_pose()
        if grasp is None:
            return
        point, rotation = grasp
        # holding = the gripper stays between "open" and "closed on nothing" for a moment.
        # Passing through that range while closing on an empty gripper does not count.
        holding = self.in_band_since is not None and self._age(self.in_band_since) >= (
            self.holding_time
        )
        if self.attached is None:
            if holding and np.linalg.norm(point - self.position) < self.attach_distance:
                self.before_attach = (self.position.copy(), self.rotation.copy())
                self.attached = (
                    rotation.T @ (self.position - point),
                    rotation.T @ self.rotation,
                )
                self.get_logger().info("cube is in the gripper, following it")
        elif self.in_band_since is None:
            self.attached = None
            if self.gripper is not None and self.gripper <= self.holding[0]:
                # closed on nothing: the cube was never lifted, it is still where it was
                self.position, self.rotation = self.before_attach
                self.get_logger().warn("gripper closed on nothing, the cube stays where it was")
            else:
                self.get_logger().info("gripper released the cube")
        if self.attached is not None:
            offset, relative = self.attached
            self.position = point + rotation @ offset
            self.rotation = rotation @ relative

    def _on_timer(self):
        if self.position is None:
            return
        hidden = self.locked or self._age(self.seen_stamp) > self.lost_after
        if hidden:
            self._update_hidden()
        if self.attached is not None:
            self.mode = "held"
        else:
            self.mode = "locked" if self.locked else ("hidden" if hidden else "seen")
        now = self.get_clock().now().to_msg()
        out = PoseStamped()
        out.header.frame_id, out.header.stamp = self.base_frame, now
        out.pose.position.x, out.pose.position.y, out.pose.position.z = (
            float(v) for v in self.position
        )
        q = matrix_to_quat(self.rotation)
        o = out.pose.orientation
        o.x, o.y, o.z, o.w = (float(v) for v in q)
        self.pub.publish(out)
        self.marker_pub.publish(MarkerArray(markers=[self._cube_marker(out)]))

    def _age(self, stamp) -> float:
        if stamp is None:
            return float("inf")
        return (self.get_clock().now() - stamp).nanoseconds * 1e-9

    def _cube_marker(self, pose: PoseStamped) -> Marker:
        m = Marker()
        m.header = pose.header
        m.ns, m.id, m.type, m.action = self.get_name(), 0, Marker.CUBE, Marker.ADD
        m.pose = pose.pose
        m.scale.x = m.scale.y = m.scale.z = self.cube_size
        color = {
            "seen": (0.1, 0.5, 0.9),
            "locked": (0.1, 0.7, 0.7),
            "hidden": (0.9, 0.8, 0.1),
            "held": (0.7, 0.2, 0.9),
        }
        m.color.r, m.color.g, m.color.b = color[self.mode]
        m.color.a = 0.8
        return m


def main():
    rclpy.init()
    node = ArucoObjectNode()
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
