#!/usr/bin/env python3
"""
obstacle_avoidance_logger.py — logs one CSV row per navigation trial:
    trial_id, platform, target_lot, success, replans, duration_s

ASSUMPTIONS (adjust the constants below if your setup differs):
  - "platform" here means which NLP backend drove the run (Groq/bot1 vs
    OpenRouter/bot3) — set PLATFORM_NAMESPACE / PLATFORM_LABEL per run.
  - Success/failure is read from the bot's existing <ns>/lot_status
    topic: "reached:<lot>" = success, "failed:<lot>" = failure.
  - A "replanning event" is counted as every Nav2 Path message published
    on <ns>/plan AFTER the first one for a given trial. Nav2's global
    planner republishes a new Path whenever it replans around a dynamic
    obstacle, so counting Path messages after the first is a standard
    proxy for replan count. If your Nav2 bringup publishes the plan on
    a different topic name, change PLAN_TOPIC below.
  - A trial starts when <ns>/target_lot receives a new command and ends
    on the next "reached:"/"failed:" status for that same target.

Run one instance per platform/trial batch, e.g.:
    python3 obstacle_avoidance_logger.py bot1 Groq
    python3 obstacle_avoidance_logger.py bot3 OpenRouter
Then drive the bot normally (via its own input node) through your
obstacle course scenarios; Ctrl+C when done to flush the CSV.
"""

import csv
import sys
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from nav_msgs.msg import Path

PLAN_TOPIC = "plan"  # change if your Nav2 global planner uses another name


class ObstacleAvoidanceLogger(Node):
    def __init__(self, namespace, platform_label):
        super().__init__('obstacle_avoidance_logger', namespace=namespace)
        self.namespace = namespace
        self.platform_label = platform_label
        self.output_csv = f"obstacle_avoidance_{namespace}.csv"

        self.create_subscription(String, 'target_lot', self.target_cb, 10)
        self.create_subscription(String, 'lot_status', self.status_cb, 10)
        self.create_subscription(Path, PLAN_TOPIC, self.plan_cb, 10)

        self.trial_id = 0
        self.current_target = None
        self.trial_start_time = None
        self.replan_count = 0
        self._seen_first_plan = False

        self.rows = []

        self.get_logger().info(
            f"[{namespace}] Logging obstacle-avoidance metrics as platform "
            f"'{platform_label}'. Drive the bot normally; Ctrl+C to save CSV."
        )

    def target_cb(self, msg):
        # a new commanded target starts a new trial
        self.trial_id += 1
        self.current_target = msg.data.split(",")[0]  # first leg if a sequence
        self.trial_start_time = time.perf_counter()
        self.replan_count = 0
        self._seen_first_plan = False

    def plan_cb(self, msg):
        if self.current_target is None:
            return
        if not self._seen_first_plan:
            self._seen_first_plan = True  # first plan for this trial, not a replan
        else:
            self.replan_count += 1

    def status_cb(self, msg):
        data = msg.data
        if self.current_target is None:
            return
        success = None
        if data.startswith("reached:"):
            success = True
        elif data.startswith("failed:"):
            success = False

        if success is not None:
            duration_s = time.perf_counter() - self.trial_start_time
            row = {
                "trial_id": self.trial_id,
                "platform": self.platform_label,
                "target_lot": self.current_target,
                "success": int(success),
                "replans": self.replan_count,
                "duration_s": round(duration_s, 2),
            }
            self.rows.append(row)
            self.get_logger().info(f"Trial {self.trial_id} logged: {row}")
            self.current_target = None  # ready for next trial

    def save_csv(self):
        if not self.rows:
            self.get_logger().warn("No trials logged, nothing to save.")
            return
        with open(self.output_csv, "w", newline="") as f:
            writer = csv.DictWriter(
                f, fieldnames=["trial_id", "platform", "target_lot", "success", "replans", "duration_s"]
            )
            writer.writeheader()
            writer.writerows(self.rows)

        n = len(self.rows)
        successes = sum(r["success"] for r in self.rows)
        success_rate = successes / n if n else 0.0
        avg_replans = sum(r["replans"] for r in self.rows) / n if n else 0.0

        print(f"\nSaved {n} trials to {self.output_csv}")
        print(f"Success rate: {success_rate:.1%} ({successes}/{n})")
        print(f"Avg replanning events per trial: {avg_replans:.2f}")


def main():
    if len(sys.argv) != 3:
        print("Usage: python3 obstacle_avoidance_logger.py <namespace> <platform_label>")
        print("e.g.:  python3 obstacle_avoidance_logger.py bot1 Groq")
        sys.exit(1)

    namespace, platform_label = sys.argv[1], sys.argv[2]

    rclpy.init()
    node = ObstacleAvoidanceLogger(namespace, platform_label)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.save_csv()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
