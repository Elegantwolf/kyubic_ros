"""Depth odometry as it was in the 2025-07 field trials (kyubic_ros 0084135), for the sim only.

2025-07 (this node):  depth -> 16-sample moving average of POSITION -> velocity = raw difference
now (C++ component):  depth -> EMA(0.4) of position -> difference -> 32-sample moving average of VELOCITY

Used by sim_bringup.launch.py with controller:=2025_07 so that closed-loop sim runs can be compared
with the 2025-07 Iwakuni bags under the same controller configuration. The C++ component then gets
no input (sim_driver publishes depth on another topic) and stays silent.
Not ported: the fresh-water scale (both configurations get the same depth input) and the reset
service (nothing calls it in the sim).
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from common_msgs.msg import Status
from driver_msgs.msg import Depth
from localization_msgs.msg import Odometry

SMA_N = 16  # DEPTH_SMA_SUMPLE_NUM in 0084135


class DepthOdometry2025(Node):
    def __init__(self):
        super().__init__("depth_odometry_2025_07")
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST)
        self.pub = self.create_publisher(Odometry, "/localization/depth/odom", qos)
        self.create_subscription(Depth, self.declare_parameter("depth_topic", "/sim/depth_2025_07").value,
                                 self.cb, qos)
        self.buf = [0.0] * SMA_N
        self.idx = 0
        self.pre_pos = 0.0
        self.pre_time = self.get_clock().now()
        self.get_logger().info("2025-07 depth odometry: 16-sample SMA on position")

    def cb(self, m: Depth):
        out = Odometry()
        out.header = m.header
        if m.status.id == Status.ERROR:
            out.status.depth.id = Status.ERROR
            self.pub.publish(out)
            return
        now = self.get_clock().now()
        dt = (now - self.pre_time).nanoseconds * 1e-9
        self.pre_time = now
        self.buf[self.idx] = float(m.depth)
        pos = sum(self.buf) / SMA_N
        vel = (pos - self.pre_pos) / dt if dt > 0 else 0.0
        self.pre_pos = pos
        self.idx = (self.idx + 1) % SMA_N
        out.pose.position.z_depth = pos
        out.twist.linear.z_depth = vel
        self.pub.publish(out)


def main():
    rclpy.init()
    n = DepthOdometry2025()
    try:
        rclpy.spin(n)
    finally:
        n.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
