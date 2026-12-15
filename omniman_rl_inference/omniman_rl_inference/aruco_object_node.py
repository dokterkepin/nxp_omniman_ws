"""Reads the cube position from the ArUco marker on its top face.

    /aruco_detections ─► cube centre and yaw in base_link ─► /pick_policy/object (PoseStamped)

The cube centre is marker_to_center below the marker, along the marker's z axis. After `samples`
detections the median is locked and later detections are ignored. Call ~/redetect to look again,
e.g. after moving the cube.
"""

from collections import deque

import numpy as np
import rclpy
import tf2_geometry_msgs  # noqa: F401  (registers PoseStamped for tf2)
from aruco_opencv_msgs.msg import ArucoDetection
from geometry_msgs.msg import PoseStamped
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener

PUBLISH_RATE = 30.0  # Hz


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
        # no defaults: everything is set in config/aruco_object.yaml
        p("detections_topic", Parameter.Type.STRING)
        p("object_topic", Parameter.Type.STRING)
        p("marker_id", Parameter.Type.INTEGER)
        p("marker_to_center", Parameter.Type.DOUBLE)  # m from the marker down to the cube centre
        p("samples", Parameter.Type.INTEGER)  # detections averaged (median) for the position
        p("base_frame", Parameter.Type.STRING)

        def param(name):
            return self.get_parameter(name).value

        self.marker_id = int(param("marker_id"))
        self.marker_to_center = float(param("marker_to_center"))
        self.base_frame = param("base_frame")

        self.positions = deque(maxlen=int(param("samples")))
        self.position = None  # cube centre in base_frame
        self.rotation = None  # cube rotation matrix in base_frame
        self.locked = False

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(ArucoDetection, param("detections_topic"), self._on_detection, 10)
        self.create_service(Trigger, "~/redetect", self._on_redetect)
        self.pub = self.create_publisher(PoseStamped, param("object_topic"), 10)
        self.create_timer(1.0 / PUBLISH_RATE, self._on_timer)
        self.get_logger().info(f"waiting for ArUco marker id {self.marker_id} on the cube")

    def _on_redetect(self, request, response):
        self.locked = False
        self.positions.clear()
        self.position = None  # nothing is published until the new reading is locked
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
        pose.header.stamp = rclpy.time.Time().to_msg()  # latest TF, the camera stamps can lag
        try:
            pose = self.tf_buffer.transform(pose, self.base_frame, timeout=Duration(seconds=0.1))
        except Exception as exc:  # tf2 raises several exception types
            self.get_logger().warn(f"cannot transform marker: {exc}", throttle_duration_sec=2.0)
            return
        o = pose.pose.orientation
        rotation = quat_to_matrix([o.x, o.y, o.z, o.w])
        p = pose.pose.position
        # marker z points out of the top face: the centre is marker_to_center below it
        self.positions.append(np.array([p.x, p.y, p.z]) - rotation[:, 2] * self.marker_to_center)
        self.position = np.median(np.array(self.positions), axis=0)
        self.rotation = rotation
        if len(self.positions) == self.positions.maxlen:
            self.locked = True
            self.get_logger().info(
                f"cube position locked at {np.round(self.position, 3).tolist()} "
                "(call ~/redetect to look again)"
            )

    def _on_timer(self):
        if not self.locked:  # the cube is published only after the reading is locked
            return
        out = PoseStamped()
        out.header.frame_id = self.base_frame
        out.header.stamp = self.get_clock().now().to_msg()
        out.pose.position.x, out.pose.position.y, out.pose.position.z = (
            float(v) for v in self.position
        )
        q = matrix_to_quat(self.rotation)
        o = out.pose.orientation
        o.x, o.y, o.z, o.w = (float(v) for v in q)
        self.pub.publish(out)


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
