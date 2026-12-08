#!/usr/bin/env python3
"""Transform FAST-LIO /Odometry (camera_init -> body) into (odom -> base_link)
and republish on /fast_lio/odom for fusion in robot_localization (ekf_filter_node).
"""

import math
from typing import Optional

import numpy as np
import rclpy
from geometry_msgs.msg import Pose
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from tf2_ros import Buffer, TransformException, TransformListener


def _quat_to_rot(x: float, y: float, z: float, w: float) -> np.ndarray:
    """Convert quaternion (x, y, z, w) to a 3x3 rotation matrix."""
    n = math.sqrt(x * x + y * y + z * z + w * w)
    if n == 0.0:
        return np.eye(3)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array(
        [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
            [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
            [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
        ],
        dtype=np.float64,
    )


def _rot_to_quat(r: np.ndarray) -> tuple:
    """Convert a 3x3 rotation matrix to quaternion (x, y, z, w)."""
    tr = r[0, 0] + r[1, 1] + r[2, 2]
    if tr > 0.0:
        s = 2.0 * math.sqrt(tr + 1.0)
        w = 0.25 * s
        x = (r[2, 1] - r[1, 2]) / s
        y = (r[0, 2] - r[2, 0]) / s
        z = (r[1, 0] - r[0, 1]) / s
    elif r[0, 0] > r[1, 1] and r[0, 0] > r[2, 2]:
        s = 2.0 * math.sqrt(1.0 + r[0, 0] - r[1, 1] - r[2, 2])
        w = (r[2, 1] - r[1, 2]) / s
        x = 0.25 * s
        y = (r[0, 1] + r[1, 0]) / s
        z = (r[0, 2] + r[2, 0]) / s
    elif r[1, 1] > r[2, 2]:
        s = 2.0 * math.sqrt(1.0 + r[1, 1] - r[0, 0] - r[2, 2])
        w = (r[0, 2] - r[2, 0]) / s
        x = (r[0, 1] + r[1, 0]) / s
        y = 0.25 * s
        z = (r[1, 2] + r[2, 1]) / s
    else:
        s = 2.0 * math.sqrt(1.0 + r[2, 2] - r[0, 0] - r[1, 1])
        w = (r[1, 0] - r[0, 1]) / s
        x = (r[0, 2] + r[2, 0]) / s
        y = (r[1, 2] + r[2, 1]) / s
        z = 0.25 * s
    return (x, y, z, w)


def _make_tf(tx: float, ty: float, tz: float, qx: float, qy: float, qz: float, qw: float) -> np.ndarray:
    mat = np.eye(4, dtype=np.float64)
    mat[:3, :3] = _quat_to_rot(qx, qy, qz, qw)
    mat[:3, 3] = [tx, ty, tz]
    return mat


class FastLioOdomRelay(Node):
    """Republishes FAST-LIO /Odometry in odom -> base_link for EKF fusion."""

    def __init__(self) -> None:
        super().__init__(
            "fast_lio_odom_relay",
            parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)],
        )
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("imu_frame", "imu_link")
        self._base_frame = self.get_parameter("base_frame").get_parameter_value().string_value
        self._imu_frame = self.get_parameter("imu_frame").get_parameter_value().string_value

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._t_base_imu: Optional[np.ndarray] = None
        self._t_imu_base: Optional[np.ndarray] = None

        self._pub = self.create_publisher(Odometry, "/fast_lio/odom", 20)
        self._sub = self.create_subscription(Odometry, "/Odometry", self._cb, 20)

    def _lookup_static_offset(self) -> bool:
        if self._t_base_imu is not None:
            return True
        try:
            tf_msg = self._tf_buffer.lookup_transform(
                self._base_frame, self._imu_frame, rclpy.time.Time()
            )
        except TransformException:
            return False
        t = tf_msg.transform.translation
        q = tf_msg.transform.rotation
        self._t_base_imu = _make_tf(t.x, t.y, t.z, q.x, q.y, q.z, q.w)
        self._t_imu_base = np.linalg.inv(self._t_base_imu)
        self.get_logger().info(
            f"Cached {self._base_frame} <- {self._imu_frame} offset: ({t.x:.3f}, {t.y:.3f}, {t.z:.3f})"
        )
        return True

    def _cb(self, msg: Odometry) -> None:
        if not self._lookup_static_offset():
            return
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        t_cam_body = _make_tf(p.x, p.y, p.z, q.x, q.y, q.z, q.w)
        t_odom_base = self._t_base_imu @ t_cam_body @ self._t_imu_base

        out = Odometry()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = "odom"
        out.child_frame_id = self._base_frame
        out.pose.pose = Pose()
        out.pose.pose.position.x = float(t_odom_base[0, 3])
        out.pose.pose.position.y = float(t_odom_base[1, 3])
        out.pose.pose.position.z = float(t_odom_base[2, 3])
        qx, qy, qz, qw = _rot_to_quat(t_odom_base[:3, :3])
        out.pose.pose.orientation.x = qx
        out.pose.pose.orientation.y = qy
        out.pose.pose.orientation.z = qz
        out.pose.pose.orientation.w = qw
        out.pose.covariance = msg.pose.covariance
        self._pub.publish(out)


def main() -> None:
    rclpy.init()
    node = FastLioOdomRelay()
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
