"""Move a target with a joystick and see it in RViz.

    /joy ──► marker (sphere, red = outside the trained area, and a box of that area)
    A    ──► publish the marker position to target_topic and call enable_service (true)
    B    ──► disable, the arm holds its position
    X    ──► look for the cube with the camera again (aruco_object ~/redetect)

The sticks only move the marker. The arm moves after A is pressed. The same node drives a
policy (target_topic /reach_policy/target, enable_service /reach_policy/enable) or the pick
and place (/pick_place/place, /pick_place/enable). The box is the target area stored in the
policy file.
"""

import json

import numpy as np
import rclpy
from geometry_msgs.msg import Point, PointStamped
from rclpy.node import Node
from sensor_msgs.msg import Joy
from std_srvs.srv import SetBool, Trigger
from visualization_msgs.msg import Marker, MarkerArray

BOX_EDGES = [
    (0, 1),
    (1, 3),
    (3, 2),
    (2, 0),
    (4, 5),
    (5, 7),
    (7, 6),
    (6, 4),
    (0, 4),
    (1, 5),
    (2, 6),
    (3, 7),
]


class TargetJoystickNode(Node):
    def __init__(self):
        super().__init__("target_joystick")
        d = self.declare_parameter
        d("policy_path", "")
        d("base_frame", "base_link")
        d("target_topic", "/reach_policy/target")
        d("enable_service", "/reach_policy/enable")
        d("redetect_service", "")
        d("send_button", 0)  # A
        d("stop_button", 1)  # B
        d("redetect_button", 2)  # X
        d("axis_forward", 1)  # left stick up/down    -> x
        d("axis_left", 0)  # left stick left/right -> y
        d("axis_up", 4)  # right stick up/down   -> z
        d("speed", 0.10)  # m/s at full stick
        d("deadzone", 0.15)
        # reachable area the marker can move in (x, y, z in base_link)
        d("workspace_min", [-0.25, -0.33, 0.0])
        d("workspace_max", [0.45, 0.33, 0.55])

        def param(name):
            return self.get_parameter(name).value

        spec = json.loads(str(np.load(param("policy_path"))["spec"]))
        self.box_min = np.array(spec["inputs"]["target"]["min"], dtype=float)
        self.box_max = np.array(spec["inputs"]["target"]["max"], dtype=float)
        self.position = (self.box_min + self.box_max) / 2.0
        self.limit_min = np.array(param("workspace_min"), dtype=float)
        self.limit_max = np.array(param("workspace_max"), dtype=float)
        self.speed = float(param("speed"))
        self.deadzone = float(param("deadzone"))
        self.axes = [param(n) for n in ("axis_forward", "axis_left", "axis_up")]
        self.buttons = {n: int(param(f"{n}_button")) for n in ("send", "stop", "redetect")}
        self.frame = param("base_frame")
        self.target_pub = self.create_publisher(PointStamped, param("target_topic"), 10)
        self.enable = self.create_client(SetBool, param("enable_service"))
        self.redetect = (
            self.create_client(Trigger, param("redetect_service"))
            if param("redetect_service")
            else None
        )

        self.joy = None
        self.prev_buttons = []
        self.sent = None  # last position sent

        self.marker_pub = self.create_publisher(MarkerArray, "/reach_target_marker", 10)
        self.create_subscription(Joy, "/joy", self._on_joy, 10)
        self.dt = 1.0 / 30.0
        self.create_timer(self.dt, self._on_timer)
        self.get_logger().info("A = send target and enable, B = stop, X = look for the cube again")

    # -- joystick -------------------------------------------------------------------------

    def _on_joy(self, msg: Joy):
        self.joy = msg
        pressed = [int(b) for b in msg.buttons]
        prev = self.prev_buttons + [0] * (len(pressed) - len(self.prev_buttons))
        if self._edge(pressed, prev, self.buttons["send"]):
            self._send()
        if self._edge(pressed, prev, self.buttons["stop"]):
            self._stop()
        if self._edge(pressed, prev, self.buttons["redetect"]):
            self._redetect()
        self.prev_buttons = pressed

    @staticmethod
    def _edge(now, before, index):
        return index < len(now) and now[index] == 1 and before[index] == 0

    def _axis(self, index):
        if self.joy is None or index >= len(self.joy.axes):
            return 0.0
        value = float(self.joy.axes[index])
        return 0.0 if abs(value) < self.deadzone else value

    # -- actions --------------------------------------------------------------------------

    def _send(self):
        msg = PointStamped()
        msg.header.frame_id = self.frame
        msg.point.x, msg.point.y, msg.point.z = (float(v) for v in self.position)
        self.target_pub.publish(msg)
        self.sent = self.position.copy()
        self.get_logger().info(f"target sent {np.round(self.position, 3).tolist()}")
        self._call(self.enable, SetBool.Request(data=True))

    def _stop(self):
        self._call(self.enable, SetBool.Request(data=False))

    def _redetect(self):
        if self.redetect is None:
            self.get_logger().warn("no redetect service is set")
            return
        self._call(self.redetect, Trigger.Request())

    def _call(self, client, request):
        if not client.service_is_ready():
            self.get_logger().warn(f"{client.srv_name} is not available")
            return
        client.call_async(request).add_done_callback(self._on_done)

    def _on_done(self, future):
        try:
            response = future.result()
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warn(f"call failed: {exc}")
            return
        if response.success:
            self.get_logger().info(response.message)
        else:
            self.get_logger().warn(response.message)

    # -- loop -----------------------------------------------------------------------------

    def _on_timer(self):
        forward, left, up = (self._axis(i) for i in self.axes)
        step = np.array([forward, left, up]) * self.speed * self.dt
        self.position = np.clip(self.position + step, self.limit_min, self.limit_max)
        self.marker_pub.publish(self._markers())

    def _markers(self) -> MarkerArray:
        now = self.get_clock().now().to_msg()

        def base(marker_id, kind):
            m = Marker()
            m.header.frame_id, m.header.stamp = self.frame, now
            m.ns, m.id, m.type, m.action = "reach_target", marker_id, kind, Marker.ADD
            m.pose.orientation.w = 1.0
            return m

        sphere = base(0, Marker.SPHERE)
        sphere.pose.position.x, sphere.pose.position.y, sphere.pose.position.z = (
            float(v) for v in self.position
        )
        sphere.scale.x = sphere.scale.y = sphere.scale.z = 0.04
        at_sent = self.sent is not None and np.linalg.norm(self.position - self.sent) < 1e-3
        inside = bool(
            np.all(self.position >= self.box_min) and np.all(self.position <= self.box_max)
        )
        if not inside:
            color = (1.0, 0.1, 0.1, 1.0)  # red: outside the area the policy was trained on
        elif at_sent:
            color = (0.1, 0.9, 0.2, 1.0)  # green: this is the position the arm was sent to
        else:
            color = (1.0, 0.6, 0.0, 1.0)  # orange: moving, not sent yet
        sphere.color.r, sphere.color.g, sphere.color.b, sphere.color.a = color

        box = base(1, Marker.LINE_LIST)
        box.scale.x = 0.004
        box.color.r = box.color.g = box.color.b = 0.8
        box.color.a = 0.8
        corners = [
            (x, y, z)
            for x in (self.box_min[0], self.box_max[0])
            for y in (self.box_min[1], self.box_max[1])
            for z in (self.box_min[2], self.box_max[2])
        ]
        for a, b in BOX_EDGES:
            for index in (a, b):
                p = Point()
                p.x, p.y, p.z = (float(v) for v in corners[index])
                box.points.append(p)
        return MarkerArray(markers=[sphere, box])


def main():
    rclpy.init()
    node = TargetJoystickNode()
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
