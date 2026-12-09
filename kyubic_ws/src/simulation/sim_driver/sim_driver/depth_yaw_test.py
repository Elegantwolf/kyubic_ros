"""Closed-loop feasibility test: depth + heading hold through the real KYUBIC stack.

  sim targets --> /planner/wrench_planner/zoh_wrench_plan (WrenchPlan)
              --> ZOH --> wrench_planner (P-PID) --> robot_force --> actuator (allocation) --> thruster
              --> sim_driver --> Isaac Sim --> sensors --> sim_driver --> localization --> odom --> ...

Phases (default): A depth 2.0 m / yaw 0 deg, B depth 2.0 m / yaw 90 deg, C depth 1.0 m / yaw 0 deg.
Logs CSV (+ summary.json) to --out.
"""

import argparse
import csv
import json
import math
import os
import time

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import WrenchStamped
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState
from localization_msgs.msg import Odometry as LocOdom
from nav_msgs.msg import Odometry as NavOdom
from planner_msgs.msg import WrenchPlan

from sim_driver import scenario_window
from driver_msgs.msg import Thruster

ZOH = "/planner/wrench_planner/zoh_wrench_planner_component"


def yaw_deg_from_quat(q):
    return math.degrees(math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))


def wrap180(a):
    return (a + 180.0) % 360.0 - 180.0


class Test(Node):
    def __init__(self, phases, out_dir):
        super().__init__("depth_yaw_test")
        self.phases = phases
        self.out_dir = out_dir
        self.pub_plan = self.create_publisher(WrenchPlan, ZOH.rsplit("/", 1)[0] + "/zoh_wrench_plan", 1)
        self.odom = None
        self.gt = None
        self.force = None
        self.thr = None
        self.create_subscription(LocOdom, "/localization/odom", lambda m: setattr(self, "odom", m), 10)
        self.create_subscription(NavOdom, "/sim/ground_truth", lambda m: setattr(self, "gt", m), 10)
        self.create_subscription(WrenchStamped, "/driver/actuator_rp2040_driver/robot_force", lambda m: setattr(self, "force", m), 10)
        self.create_subscription(Thruster, "/driver/actuator_rp2040_driver/thruster", lambda m: setattr(self, "thr", m), 10)
        self.cli = self.create_client(ChangeState, ZOH + "/change_state")

    def now(self):
        """Node clock [s]: wall time, or /clock with use_sim_time:=true."""
        return self.get_clock().now().nanoseconds * 1e-9

    def wait_clock(self, timeout=60.0):
        """With use_sim_time the clock reads 0 until the first /clock message."""
        t0 = time.monotonic()
        while self.get_clock().now().nanoseconds == 0:
            rclpy.spin_once(self, timeout_sec=0.1)
            if time.monotonic() - t0 > timeout:
                raise RuntimeError("no /clock (use_sim_time is true but the simulator publishes no clock)")

    def lifecycle(self, tid):
        if not self.cli.wait_for_service(timeout_sec=10.0):
            raise RuntimeError("ZOH lifecycle service not available")
        fut = self.cli.call_async(ChangeState.Request(transition=Transition(id=tid)))
        rclpy.spin_until_future_complete(self, fut, timeout_sec=5.0)
        ok = fut.result() is not None and fut.result().success
        self.get_logger().info(f"ZOH transition {tid}: {'ok' if ok else 'FAILED'}")
        return ok

    def wait_for_data(self, timeout=60.0):
        self.wait_clock()
        t0 = self.now()
        while self.now() - t0 < timeout:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.odom is not None and self.gt is not None:
                return True
        return False

    def run(self):
        if not self.wait_for_data():
            raise RuntimeError("no /localization/odom or /sim/ground_truth received")
        self.lifecycle(Transition.TRANSITION_CONFIGURE)
        self.lifecycle(Transition.TRANSITION_ACTIVATE)

        os.makedirs(self.out_dir, exist_ok=True)
        f = open(os.path.join(self.out_dir, "log.csv"), "w", newline="")
        w = csv.writer(f)
        w.writerow(["t", "phase", "tgt_depth", "tgt_yaw",
                    "odom_x", "odom_y", "odom_depth", "odom_roll", "odom_yaw",
                    "gt_x", "gt_y", "gt_depth", "gt_yaw",
                    "fx", "fy", "fz", "tx", "tz",
                    "thr1", "thr2", "thr3", "thr4", "thr5", "thr6"])
        t_start = self.now()
        t_end_total = sum(p["dur"] for p in self.phases)
        next_pub = 0.0
        rows = []
        while True:
            t = self.now() - t_start
            if t >= t_end_total:
                break
            acc = 0.0
            for i, ph in enumerate(self.phases):
                acc += ph["dur"]
                if t < acc:
                    idx, cur = i, ph
                    break
            if t >= next_pub:
                next_pub = t + 0.1
                plan = WrenchPlan()
                plan.header.stamp = self.get_clock().now().to_msg()
                plan.z_mode = WrenchPlan.Z_MODE_DEPTH
                plan.has_master = False
                plan.has_slave = False
                plan.targets.x = 0.0
                plan.targets.y = 0.0
                plan.targets.z = cur["depth"]
                plan.targets.roll = 0.0
                plan.targets.yaw = cur["yaw"]
                self.pub_plan.publish(plan)
                o, g, fo, th = self.odom, self.gt, self.force, self.thr
                row = [round(t, 3), idx, cur["depth"], cur["yaw"],
                       o.pose.position.x, o.pose.position.y, o.pose.position.z_depth,
                       o.pose.orientation.x, o.pose.orientation.z,
                       g.pose.pose.position.x, g.pose.pose.position.y, g.pose.pose.position.z,
                       yaw_deg_from_quat(g.pose.pose.orientation)]
                row += ([fo.wrench.force.x, fo.wrench.force.y, fo.wrench.force.z, fo.wrench.torque.x, fo.wrench.torque.z]
                        if fo else [math.nan] * 5)
                row += ([th.thr1, th.thr2, th.thr3, th.thr4, th.thr5, th.thr6] if th else [math.nan] * 6)
                w.writerow(row)
                rows.append(row)
            rclpy.spin_once(self, timeout_sec=0.02)
        f.close()

        # summary: last 5 s of each phase, using ground truth (NED: z = depth)
        summary = {"phases": []}
        acc = 0.0
        for i, ph in enumerate(self.phases):
            t0, acc = acc, acc + ph["dur"]
            seg = [r for r in rows if r[1] == i and r[0] >= acc - 5.0]
            if not seg:
                continue
            dz = [r[11] - ph["depth"] for r in seg]
            dy = [wrap180(r[12] - ph["yaw"]) for r in seg]
            dxy = [math.hypot(r[9], r[10]) for r in seg]
            summary["phases"].append({
                "phase": i, "target_depth": ph["depth"], "target_yaw": ph["yaw"],
                "gt_depth_err_mean": sum(dz) / len(dz), "gt_depth_err_maxabs": max(map(abs, dz)),
                "gt_yaw_err_mean": sum(dy) / len(dy), "gt_yaw_err_maxabs": max(map(abs, dy)),
                "gt_horizontal_drift_m": max(dxy),
            })
        with open(os.path.join(self.out_dir, "summary.json"), "w") as fs:
            json.dump(summary, fs, indent=2)
        self.get_logger().info("SUMMARY " + json.dumps(summary))
        return summary


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="/sim_data/tests/depth_yaw_" + time.strftime("%Y%m%dT%H%M%S"))
    ap.add_argument("--phase-dur", type=float, default=30.0)
    args, _ = ap.parse_known_args()
    phases = [
        {"depth": 2.0, "yaw": 0.0, "dur": args.phase_dur},
        {"depth": 2.0, "yaw": 90.0, "dur": args.phase_dur},
        {"depth": 1.0, "yaw": 0.0, "dur": args.phase_dur},
    ]
    rclpy.init()
    node = Test(phases, args.out)
    scenario_window.track(node, node.pub_plan)
    try:
        node.run()
    finally:
        scenario_window.write(node, args.out, 0.1)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
