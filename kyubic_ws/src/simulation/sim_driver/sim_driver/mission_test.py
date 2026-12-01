"""Mission-like closed-loop scenario for comparing the sim with the 2025-07 Iwakuni bags.

Publishes WrenchPlan targets to the ZOH (same entry point as the field missions) at a fixed period
(the 2025-07 missions sent a plan every 0.3 s, hence the default). Record the run with
`ros2 bag record` and analyse it with kyubic_oceansim/tools/kyubic_quasi_static.py, the same tool
used on the field bags.

Phases (depth D):
  settle   60 s  D, yaw 0, hold x/y
  hold    150 s  D, yaw 0, hold x/y          -> depth-hold quality, buoyancy the controller cancels
  turn x4  40 s each: yaw 90, 180, 90, 0     -> heading steps like waypoint switches
  surge    90 s  D, yaw 0, x target 100 m ahead (P-PID saturates fx at 30 N as in the field)
  hold    150 s  D, yaw 0, hold x/y
"""

import argparse
import json
import os
import time

import rclpy
from rclpy.node import Node

from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState
from localization_msgs.msg import Odometry as LocOdom
from planner_msgs.msg import WrenchPlan

ZOH = "/planner/wrench_planner/zoh_wrench_planner_component"


def phases(depth):
    return ([("settle", 60, depth, 0.0, "hold"), ("hold", 150, depth, 0.0, "hold")]
            + [(f"turn{i}", 40, depth, y, "hold") for i, y in enumerate((90.0, 180.0, 90.0, 0.0))]
            + [("surge", 90, depth, 0.0, "surge"), ("hold2", 150, depth, 0.0, "hold")])


class Mission(Node):
    def __init__(self):
        super().__init__("mission_test")
        self.pub = self.create_publisher(WrenchPlan, "/planner/wrench_planner/zoh_wrench_plan", 1)
        self.odom = None
        self.create_subscription(LocOdom, "/localization/odom", lambda m: setattr(self, "odom", m), 10)
        self.cli = self.create_client(ChangeState, ZOH + "/change_state")

    def lifecycle(self, tid):
        if not self.cli.wait_for_service(timeout_sec=10.0):
            raise RuntimeError("ZOH lifecycle service not available")
        fut = self.cli.call_async(ChangeState.Request(transition=Transition(id=tid)))
        rclpy.spin_until_future_complete(self, fut, timeout_sec=5.0)

    def run(self, plan, period):
        t0 = time.time()
        while self.odom is None:
            rclpy.spin_once(self, timeout_sec=0.1)
            if time.time() - t0 > 60:
                raise RuntimeError("no /localization/odom")
        self.lifecycle(Transition.TRANSITION_CONFIGURE)
        self.lifecycle(Transition.TRANSITION_ACTIVATE)
        x0, y0 = self.odom.pose.position.x, self.odom.pose.position.y
        log = []
        t_start = time.time()
        for name, dur, depth, yaw, mode in plan:
            ph_start = time.time()
            xh = self.odom.pose.position.x
            tx = xh + 100.0 if mode == "surge" else xh
            log.append({"phase": name, "t_start": ph_start - t_start, "dur": dur, "depth": depth, "yaw": yaw,
                        "mode": mode, "unix_start": ph_start})
            self.get_logger().info(f"phase {name}: depth {depth} yaw {yaw} {mode}")
            nxt = ph_start
            while time.time() - ph_start < dur:
                if time.time() >= nxt:
                    nxt += period
                    m = WrenchPlan()
                    m.header.stamp = self.get_clock().now().to_msg()
                    m.z_mode = WrenchPlan.Z_MODE_DEPTH
                    m.has_master = m.has_slave = False
                    m.targets.x, m.targets.y, m.targets.z = tx, y0, depth
                    m.targets.roll, m.targets.yaw = 0.0, yaw
                    self.pub.publish(m)
                rclpy.spin_once(self, timeout_sec=0.01)
        return log


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--depth", type=float, default=3.0)
    ap.add_argument("--plan-period", type=float, default=0.3)
    args, _ = ap.parse_known_args()
    rclpy.init()
    n = Mission()
    try:
        log = n.run(phases(args.depth), args.plan_period)
        os.makedirs(args.out, exist_ok=True)
        with open(os.path.join(args.out, "phases.json"), "w") as f:
            json.dump({"plan_period_s": args.plan_period, "phases": log}, f, indent=1)
    finally:
        n.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
