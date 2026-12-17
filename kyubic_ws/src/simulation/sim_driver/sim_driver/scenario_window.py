"""Scenario window for the run-validity check (ksim): node-clock times of the first and last WrenchPlan.

ksim checks that thruster commands kept coming at the plan period while the scenario was sending
plans. Outside that window gaps are expected (start-up, and the ZOH's 1 s timeout after the last plan).
If the scenario changes the plan period (node.plan_period_schedule = [[node-clock time, period], ...]),
scenario.json also carries that schedule.
"""

import json
import os


def track(node, pub):
    """Wrap pub.publish so that node.plan_window = [first, last] publish time [s, node clock]."""
    node.plan_window = [None, None]
    orig = pub.publish

    def publish(msg):
        t = node.get_clock().now().nanoseconds * 1e-9
        if node.plan_window[0] is None:
            node.plan_window[0] = t
        node.plan_window[1] = t
        orig(msg)

    pub.publish = publish


def write(node, out_dir, plan_period):
    os.makedirs(out_dir, exist_ok=True)
    t0, t1 = getattr(node, "plan_window", (None, None))
    s = {"t_first_plan": t0, "t_last_plan": t1, "plan_period_s": plan_period,
         "use_sim_time": bool(node.get_parameter("use_sim_time").value)}
    if getattr(node, "plan_period_schedule", None):
        s["plan_period_schedule"] = node.plan_period_schedule
    with open(os.path.join(out_dir, "scenario.json"), "w") as f:
        json.dump(s, f, indent=1)
