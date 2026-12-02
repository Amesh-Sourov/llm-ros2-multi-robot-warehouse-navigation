#!/usr/bin/env python3
"""
coordination_metrics_logger.py — logs multi-robot coordination metrics
across a two-robot simultaneous run: total waiting time per bot,
collision count, and deadlock count. Writes one summary CSV row per run
on shutdown (Ctrl+C).

ASSUMPTIONS (adjust the constants below if your setup differs):
  - Namespaces default to bot1/bot2 — change BOT_NAMESPACES if you're
    running a different pair (e.g. bot1/bot3).
  - Waiting time: read from each bot's existing <ns>/lot_status topic.
    A "waiting_for_lot:<lot>" message starts a wait window; it ends the
    next time that bot publishes "heading_to:" or "reached:". Total
    waiting time per bot is the sum of these windows.
  - Collision detection: each bot's LiDAR scan on <ns>/scan
    (sensor_msgs/LaserScan). If the minimum range reading drops below
    COLLISION_RANGE_THRESHOLD_M, that's flagged as a collision event.
    Debounced with COLLISION_DEBOUNCE_S so one contact isn't counted
    many times across consecutive scans. If you have a bumper/contact
    sensor instead, swap the scan_cb logic for that topic.
  - Deadlock detection: if BOTH bots are simultaneously in a
    "waiting_for_lot" state continuously for longer than
    DEADLOCK_TIMEOUT_S, that episode counts as one deadlock. Counted
    once per continuous overlapping-wait episode, not per second.

Run (one instance covers both bots for the whole run):
    python3 coordination_metrics_logger.py
Then run your normal two-robot simultaneous scenario; Ctrl+C when the
run ends to save the summary CSV.
"""

import csv
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from sensor_msgs.msg import LaserScan

BOT_NAMESPACES = ["bot1", "bot2"]  # change if logging a different pair
COLLISION_RANGE_THRESHOLD_M = 0.15
COLLISION_DEBOUNCE_S = 2.0
DEADLOCK_TIMEOUT_S = 10.0
OUTPUT_CSV = "coordination_metrics.csv"


class BotState:
    def __init__(self, namespace):
        self.namespace = namespace
        self.waiting = False
        self.wait_start = None
        self.total_wait_s = 0.0
        self.last_collision_time = None
        self.collision_count = 0


class CoordinationMetricsLogger(Node):
    def __init__(self):
        super().__init__('coordination_metrics_logger')
        self.bots = {ns: BotState(ns) for ns in BOT_NAMESPACES}

        for ns in BOT_NAMESPACES:
            self.create_subscription(
                String, f'/{ns}/lot_status', self._make_status_cb(ns), 10
            )
            self.create_subscription(
                LaserScan, f'/{ns}/scan', self._make_scan_cb(ns), 10
            )

        self.deadlock_count = 0
        self.deadlock_start = None
        # poll for deadlock condition periodically rather than only on
        # message callbacks, so a stall doesn't slip by unnoticed
        self.create_timer(1.0, self._check_deadlock)

        self.run_start = time.perf_counter()
        self.get_logger().info(
            f"Logging coordination metrics for {BOT_NAMESPACES}. "
            "Run your two-robot scenario now; Ctrl+C to save summary."
        )

    def _make_status_cb(self, ns):
        def cb(msg):
            data = msg.data
            bot = self.bots[ns]
            if data.startswith("waiting_for_lot:") or data.startswith("waiting:"):
                if not bot.waiting:
                    bot.waiting = True
                    bot.wait_start = time.perf_counter()
            elif data.startswith("heading_to:") or data.startswith("reached:"):
                if bot.waiting:
                    bot.total_wait_s += time.perf_counter() - bot.wait_start
                    bot.waiting = False
                    bot.wait_start = None
        return cb

    def _make_scan_cb(self, ns):
        def cb(msg):
            bot = self.bots[ns]
            valid_ranges = [r for r in msg.ranges if r > 0.0]
            if not valid_ranges:
                return
            min_range = min(valid_ranges)
            if min_range < COLLISION_RANGE_THRESHOLD_M:
                now = time.perf_counter()
                if (bot.last_collision_time is None
                        or now - bot.last_collision_time > COLLISION_DEBOUNCE_S):
                    bot.collision_count += 1
                    self.get_logger().warn(f"[{ns}] Collision event #{bot.collision_count}")
                bot.last_collision_time = now
        return cb

    def _check_deadlock(self):
        all_waiting = all(bot.waiting for bot in self.bots.values())
        now = time.perf_counter()
        if all_waiting:
            if self.deadlock_start is None:
                self.deadlock_start = now
            elif now - self.deadlock_start > DEADLOCK_TIMEOUT_S:
                self.deadlock_count += 1
                self.get_logger().warn(f"Deadlock episode #{self.deadlock_count} detected")
                # reset so this episode isn't counted again until bots
                # exit and re-enter the all-waiting state
                self.deadlock_start = None
        else:
            self.deadlock_start = None

    def save_summary(self):
        run_duration_s = time.perf_counter() - self.run_start

        # close out any wait window still open at shutdown
        for bot in self.bots.values():
            if bot.waiting:
                bot.total_wait_s += time.perf_counter() - bot.wait_start

        row = {"run_duration_s": round(run_duration_s, 2),
               "deadlock_count": self.deadlock_count}
        for ns, bot in self.bots.items():
            row[f"{ns}_total_wait_s"] = round(bot.total_wait_s, 2)
            row[f"{ns}_collision_count"] = bot.collision_count

        with open(OUTPUT_CSV, "w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=list(row.keys()))
            writer.writeheader()
            writer.writerow(row)

        print(f"\nSaved run summary to {OUTPUT_CSV}")
        for k, v in row.items():
            print(f"  {k}: {v}")


def main():
    rclpy.init()
    node = CoordinationMetricsLogger()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.save_summary()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
