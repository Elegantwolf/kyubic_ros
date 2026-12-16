"""Simulation driver: bridges OceanSim/Isaac Sim topics <-> KYUBIC driver_msgs.

Replaces the serial hardware drivers (imu_driver, sensors_esp32_driver/depth, dvl_driver)
so that localization / planner / controller / actuator run unmodified.

Sim side (published by Isaac Sim, standard msgs only):
  /sim/imu            sensor_msgs/Imu          body FRD, orientation = FRD w.r.t. NED, rad, rad/s, m/s^2 (specific force)
  /sim/pressure       sensor_msgs/FluidPressure  [Pa] absolute (non-finite: driver error message)
  /sim/dvl            geometry_msgs/TwistStamped  velocity at DVL, body FRD [m/s]
  /sim/dvl_altitude   sensor_msgs/Range          [m]  (NaN/inf when no bottom lock)
  /sim/thrusters      std_msgs/Float32MultiArray  <- we publish: thr1..thr6 [N]

Robot side (same topics / units / axis conventions as the real drivers):
  /driver/imu_driver/imu                 driver_msgs/IMU   (orient [deg], gyro [deg/s], accel [mG], IMU mounting axes)
  /driver/sensors_esp32_driver/depth     driver_msgs/Depth [m, positive down]
  /driver/dvl_driver/dvl                 driver_msgs/DVL
  /driver/actuator_rp2040_driver/heartbeat  std_msgs/Bool (keeps actuator from zeroing thrust)
"""

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from common_msgs.msg import Status
from driver_msgs.msg import DVL, IMU, Depth, Thruster
from geometry_msgs.msg import TwistStamped
from sensor_msgs.msg import FluidPressure, Imu, Range
from std_msgs.msg import Bool, Float32MultiArray

G = 9.80665


def quat_to_rpy(x, y, z, w):
    """ZYX Euler (roll, pitch, yaw) [rad] from quaternion."""
    sinr = 2.0 * (w * x + y * z)
    cosr = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr, cosr)
    sinp = max(-1.0, min(1.0, 2.0 * (w * y - z * x)))
    pitch = math.asin(sinp)
    siny = 2.0 * (w * z + x * y)
    cosy = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny, cosy)
    return roll, pitch, yaw


class SimDriver(Node):
    def __init__(self):
        super().__init__("sim_driver")
        self.water_density = self.declare_parameter("water_density", 1000.0).value
        self.atmosphere_pressure = self.declare_parameter("atmosphere_pressure", 101325.0).value
        self.heartbeat_rate = self.declare_parameter("heartbeat_rate", 5.0).value
        # controller:=2025_07 reroutes depth to the 2025-07 depth odometry node (see sim_bringup.launch.py)
        depth_topic = self.declare_parameter("depth_topic", "/driver/sensors_esp32_driver/depth").value

        sensor_qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST)

        self.pub_imu = self.create_publisher(IMU, "/driver/imu_driver/imu", sensor_qos)
        self.pub_depth = self.create_publisher(Depth, depth_topic, sensor_qos)
        self.pub_dvl = self.create_publisher(DVL, "/driver/dvl_driver/dvl", sensor_qos)
        self.pub_hb = self.create_publisher(Bool, "/driver/actuator_rp2040_driver/heartbeat", 10)
        self.pub_thr = self.create_publisher(Float32MultiArray, "/sim/thrusters", 10)

        self.create_subscription(Imu, "/sim/imu", self.cb_imu, sensor_qos)
        self.create_subscription(FluidPressure, "/sim/pressure", self.cb_pressure, sensor_qos)
        self.create_subscription(TwistStamped, "/sim/dvl", self.cb_dvl, sensor_qos)
        self.create_subscription(Range, "/sim/dvl_altitude", self.cb_alt, sensor_qos)
        self.create_subscription(Thruster, "/driver/actuator_rp2040_driver/thruster", self.cb_thruster, 10)

        self.altitude = float("nan")
        self.create_timer(1.0 / self.heartbeat_rate, self.cb_heartbeat)
        self.get_logger().info("sim_driver started (bridging /sim/* <-> /driver/*)")

    # ---- sim -> robot -------------------------------------------------------
    def cb_imu(self, m: Imu):
        # body FRD values
        roll, pitch, yaw = quat_to_rpy(m.orientation.x, m.orientation.y, m.orientation.z, m.orientation.w)
        p, q, r = m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z
        ax, ay, az = m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z

        # Inverse of localization/imu_transform_component.cpp mounting transform:
        #   roll = orient.y, pitch = -orient.x, yaw = orient.z
        #   gyro_body_x = gyro.y, gyro_body_y = -gyro.x, gyro_body_z = gyro.z
        out = IMU()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = "imu"
        out.status.id = Status.NORMAL
        out.temperature = 25.0
        out.orient.x = -math.degrees(pitch)
        out.orient.y = math.degrees(roll)
        out.orient.z = math.degrees(yaw)
        out.gyro.x = -math.degrees(q)
        out.gyro.y = math.degrees(p)
        out.gyro.z = math.degrees(r)
        mg = 1000.0 / G  # m/s^2 -> mG
        out.accel.x = -ay * mg
        out.accel.y = ax * mg
        out.accel.z = az * mg
        out.qtn = m.orientation
        self.pub_imu.publish(out)

    def cb_pressure(self, m: FluidPressure):
        if not math.isfinite(m.fluid_pressure):
            # depth_sensor_error (kyubic_oceansim faults): the driver's error message as recorded in the field
            # (rosbag2_2025_07_30-01_01_59 from 877.96 s): status ERROR, every other field left at its default
            out = Depth()
            out.status.id = Status.ERROR
            self.pub_depth.publish(out)
            return
        out = Depth()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = "depth"
        out.status.id = Status.NORMAL
        out.watertype = Depth.FRESH_WATER
        out.depth = float(max(0.0, (m.fluid_pressure - self.atmosphere_pressure) / (self.water_density * G)))
        out.temperature = 20.0
        self.pub_depth.publish(out)

    def cb_alt(self, m: Range):
        self.altitude = m.range

    def cb_dvl(self, m: TwistStamped):
        v = m.twist.linear
        valid = all(math.isfinite(c) for c in (v.x, v.y, v.z))
        out = DVL()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = "dvl"
        out.status.id = Status.NORMAL if valid else Status.ERROR
        out.velocity.x = v.x if valid else 0.0
        out.velocity.y = v.y if valid else 0.0
        out.velocity.z = v.z if valid else 0.0
        out.velocity_valid = valid
        out.btm_status_echo_amplitude = [False] * 4
        out.btm_status_correlation = [False] * 4
        out.altitude = float(self.altitude) if math.isfinite(self.altitude) else 0.0
        self.pub_dvl.publish(out)

    # ---- robot -> sim -------------------------------------------------------
    def cb_thruster(self, m: Thruster):
        self.pub_thr.publish(Float32MultiArray(data=[m.thr1, m.thr2, m.thr3, m.thr4, m.thr5, m.thr6]))

    def cb_heartbeat(self):
        self.pub_hb.publish(Bool(data=True))


def main():
    rclpy.init()
    node = SimDriver()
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
