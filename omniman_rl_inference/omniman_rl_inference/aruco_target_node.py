"""Turns an ArUco marker into a reach target.

    /aruco_detections (ArucoDetection) -> median of last N samples
    -> /reach_policy/target (PointStamped)

The point is the marker centre in the camera frame; policy_node converts it to base_link with TF.
A new target is only published when the marker has been steady for `samples` frames and has
moved more than `min_move` since the last one, so the policy is not retargeted by detection noise.
"""

from collections import deque

import numpy as np
import rclpy
from aruco_opencv_msgs.msg import ArucoDetection
from geometry_msgs.msg import PointStamped
from rclpy.node import Node


class ArucoTargetNode(Node):
    def __init__(self):
        super().__init__("aruco_target")
        self.declare_parameter("detections_topic", "/aruco_detections")
        self.declare_parameter("target_topic", "/reach_policy/target")
        self.declare_parameter("marker_id", 0)
        self.declare_parameter("samples", 8)  # frames that must agree before publishing
        self.declare_parameter("max_spread", 0.01)  # m, largest allowed spread inside those frames
        self.declare_parameter(
            "min_move", 0.02
        )  # m, minimum change from the last published target

        self.marker_id = int(self.get_parameter("marker_id").value)
        self.samples = int(self.get_parameter("samples").value)
        self.max_spread = float(self.get_parameter("max_spread").value)
        self.min_move = float(self.get_parameter("min_move").value)

        self.history = deque(maxlen=self.samples)
        self.frame_id = ""
        self.last_published = None

        self.pub = self.create_publisher(
            PointStamped, self.get_parameter("target_topic").value, 10
        )
        self.create_subscription(
            ArucoDetection, self.get_parameter("detections_topic").value, self._on_detection, 10
        )
        self.get_logger().info(f"waiting for ArUco marker id {self.marker_id}")

    def _on_detection(self, msg: ArucoDetection):
        marker = next((m for m in msg.markers if m.marker_id == self.marker_id), None)
        if marker is None:
            self.history.clear()
            return
        p = marker.pose.position
        self.history.append([p.x, p.y, p.z])
        self.frame_id = msg.header.frame_id
        if len(self.history) < self.samples:
            return

        pts = np.array(self.history)
        if np.ptp(pts, axis=0).max() > self.max_spread:
            return  # marker is still moving or the detection is noisy
        point = np.median(pts, axis=0)
        if (
            self.last_published is not None
            and np.linalg.norm(point - self.last_published) < self.min_move
        ):
            return

        out = PointStamped()
        out.header.frame_id = self.frame_id
        out.header.stamp = rclpy.time.Time().to_msg()  # latest available TF
        out.point.x, out.point.y, out.point.z = (float(v) for v in point)
        self.pub.publish(out)
        self.last_published = point
        self.get_logger().info(
            f"marker {self.marker_id} at {np.round(point, 3).tolist()} in {self.frame_id}"
        )


def main():
    rclpy.init()
    node = ArucoTargetNode()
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
