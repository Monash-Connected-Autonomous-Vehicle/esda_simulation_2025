#!/usr/bin/env python3
"""Filter non-finite (inf/NaN) points from Gazebo PointCloud2 and add a zero 'time' field
so FAST-LIO's Velodyne handler processes simulated scans cleanly without modifying FAST-LIO.
"""

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, PointField


class SimPointCloudSanitizer(Node):
    def __init__(self) -> None:
        super().__init__(
            "sim_pointcloud_sanitizer",
            parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)],
        )
        self.pub = self.create_publisher(PointCloud2, "/velodyne_points_sanitized", 10)
        self.sub = self.create_subscription(
            PointCloud2, "/velodyne_points", self._cb, qos_profile_sensor_data
        )
        self._out_fields = [
            PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(name="intensity", offset=16, datatype=PointField.FLOAT32, count=1),
            PointField(name="ring", offset=20, datatype=PointField.UINT16, count=1),
            PointField(name="time", offset=24, datatype=PointField.FLOAT32, count=1),
        ]
        self._in_dtype = np.dtype(
            {
                "names": ["x", "y", "z", "intensity", "ring"],
                "formats": ["<f4", "<f4", "<f4", "<f4", "<u2"],
                "offsets": [0, 4, 8, 16, 24],
                "itemsize": 32,
            }
        )
        self._out_dtype = np.dtype(
            {
                "names": ["x", "y", "z", "intensity", "ring", "time"],
                "formats": ["<f4", "<f4", "<f4", "<f4", "<u2", "<f4"],
                "offsets": [0, 4, 8, 16, 20, 24],
                "itemsize": 32,
            }
        )

    def _cb(self, msg: PointCloud2) -> None:
        if msg.point_step != 32:
            return
        n_pts = msg.width * msg.height
        if n_pts == 0:
            return
        arr = np.frombuffer(msg.data, dtype=self._in_dtype, count=n_pts)
        mask = np.isfinite(arr["x"]) & np.isfinite(arr["y"]) & np.isfinite(arr["z"])
        valid = arr[mask]
        if valid.size == 0:
            return

        out = np.zeros(valid.size, dtype=self._out_dtype)
        out["x"] = valid["x"]
        out["y"] = valid["y"]
        out["z"] = valid["z"]
        out["intensity"] = valid["intensity"]
        out["ring"] = valid["ring"]
        out["time"] = 0.0

        out_msg = PointCloud2()
        out_msg.header = msg.header
        out_msg.height = 1
        out_msg.width = int(valid.size)
        out_msg.fields = self._out_fields
        out_msg.is_bigendian = False
        out_msg.point_step = 32
        out_msg.row_step = 32 * int(valid.size)
        out_msg.is_dense = True
        out_msg.data = out.tobytes()
        self.pub.publish(out_msg)


def main() -> None:
    rclpy.init()
    node = SimPointCloudSanitizer()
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
