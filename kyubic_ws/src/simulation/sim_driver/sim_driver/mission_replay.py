"""Replay the target sequence of a recorded field mission in the simulator (time-indexed).

Input: JSON written by kyubic_oceansim/tools/extract_mission_targets.py (target change points of a
2025-07 field bag). After a pre-roll holding the first target, the node publishes WrenchPlan
messages to the ZOH every plan period with the target that was active at the same time in the
field mission. The switch times are those of the field run (the field mission switched on waypoint
arrival); the simulator does not re-decide them, so the two runs can be compared sample by sample.

Optional "preroll": {"s": S, "target": [x, y, depth, roll, yaw]} in the mission JSON: hold that
pose (the field vehicle's pose at t = 0) for S seconds instead of the first target for 30 s. Used for
missions cut from the middle of a dive.

Optional "plan_period_schedule": [[t_s, period_s], ...] in the mission JSON: from mission time t_s on,
send plans every period_s instead (e.g. the field control chain dropping to ~1 Hz when the depth driver
failed in dive 0730-1). The schedule goes to phases.json (mission time) and scenario.json (node-clock
time), so that ksim checks the command gaps against the period in force.

Writes phases.json with the wall-clock start of the replay (t = 0 of the field mission), and publishes
that start once on /sim/mission_t0 (std_msgs/Float64 [s, node clock], latched): the simulator times its
fault schedule (kyubic_oceansim --faults) from it.
"""

import argparse
import json
import os
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Float64

from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState
from localization_msgs.msg import Odometry as LocOdom
from planner_msgs.msg import WrenchPlan

from sim_driver import scenario_window

ZOH = "/planner/wrench_planner/zoh_wrench_planner_component"


class Replay(Node):
    def __init__(self):
        super().__init__("mission_replay")
        self.pub = self.create_publisher(WrenchPlan, "/planner/wrench_planner/zoh_wrench_plan", 1)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_t0 = self.create_publisher(Float64, "/sim/mission_t0", latched)
        self.odom = None
        self.create_subscription(LocOdom, "/localization/odom", lambda m: setattr(self, "odom", m), 10)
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

    def send(self, tgt):
        _, x, y, z, roll, yaw = tgt
        m = WrenchPlan()
        m.header.stamp = self.get_clock().now().to_msg()
        m.z_mode = WrenchPlan.Z_MODE_DEPTH
        m.has_master = m.has_slave = False
        m.targets.x, m.targets.y, m.targets.z = x, y, z
        m.targets.roll, m.targets.yaw = roll, yaw
        self.pub.publish(m)

    def hold(self, until, period, target_at):
        """Send target_at(now) every period [s] until `until`; period may be a function of now."""
        nxt = self.now()
        while self.now() < until:
            if self.now() >= nxt:
                nxt += period(self.now()) if callable(period) else period
                self.send(target_at(self.now()))
            rclpy.spin_once(self, timeout_sec=0.01)

    def run(self, mission, period, preroll):
        self.wait_clock()
        t0 = self.now()
        while self.odom is None:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.now() - t0 > 60:
                raise RuntimeError("no /localization/odom")
        self.lifecycle(Transition.TRANSITION_CONFIGURE)
        self.lifecycle(Transition.TRANSITION_ACTIVATE)
        tg = mission["targets"]
        # A mission cut from the middle of a dive starts where the field vehicle was at t = 0
        # (mission["preroll"]["target"] = [x, y, depth, roll, yaw]), not at its first target.
        pre = mission.get("preroll", {})
        first = [0.0, *pre["target"]] if "target" in pre else tg[0]
        self.get_logger().info(f"pre-roll {preroll:.0f} s on {first[1:]}")
        self.hold(self.now() + preroll, period, lambda now: first)
        start = self.now()
        self.pub_t0.publish(Float64(data=start))
        idx = [0]

        def target_at(now):
            t = now - start
            while idx[0] + 1 < len(tg) and tg[idx[0] + 1][0] <= t:
                idx[0] += 1
                self.get_logger().info(f"t={t:7.1f} target {tg[idx[0]][1:]}")
            return tg[idx[0]]

        sched = sorted([float(t), float(p)] for t, p in mission.get("plan_period_schedule", []))
        self.plan_period_schedule = [[start + t, p] for t, p in sched]  # node clock, for scenario.json
        cur = [period]

        def period_at(now):
            p = period
            for ts, ps in sched:
                if now - start >= ts:
                    p = ps
            if p != cur[0]:
                self.get_logger().info(f"t={now - start:7.1f} plan period {cur[0]} -> {p} s")
                cur[0] = p
            return p

        self.get_logger().info(f"replay of {mission['source']} ({mission['t_end_s']:.0f} s) started")
        self.hold(start + mission["t_end_s"], period_at if sched else period, target_at)
        log = {"source": mission["source"], "plan_period_s": period, "preroll_s": preroll,
               "replay_unix_start": start, "t_end_s": mission["t_end_s"]}
        if sched:
            log["plan_period_schedule"] = sched
        return log


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--targets", required=True, help="JSON from tools/extract_mission_targets.py")
    ap.add_argument("--out", required=True)
    ap.add_argument("--plan-period", type=float, default=None, help="default: the field mission's")
    ap.add_argument("--preroll", type=float, default=None,
                    help="[s] default: the mission's preroll.s, else 30")
    args, _ = ap.parse_known_args()
    with open(args.targets) as f:
        mission = json.load(f)
    period = args.plan_period or mission["plan_period_s"]
    preroll = args.preroll or mission.get("preroll", {}).get("s", 30.0)
    rclpy.init()
    n = Replay()
    scenario_window.track(n, n.pub)
    try:
        log = n.run(mission, period, preroll)
        os.makedirs(args.out, exist_ok=True)
        with open(os.path.join(args.out, "phases.json"), "w") as f:
            json.dump(log, f, indent=1)
    finally:
        scenario_window.write(n, args.out, period)
        n.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
