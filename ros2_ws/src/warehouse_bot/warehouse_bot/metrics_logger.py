#!/usr/bin/env python3
"""
metrics_logger.py — subscribes to both bots' lot_status topics
(/bot1/lot_status from the Groq node, /bot3/lot_status from the
OpenRouter node), timestamps every event to a CSV, and prints a
running summary of the Table VI navigation/coordination metrics:

  - per-lot success rate  (reached vs. failed, per platform)
  - per-lot completion time  (heading_to -> reached/failed gap)
  - deadlock count  (waiting_for_lot held longer than DEADLOCK_TIMEOUT_S
    with no resolving event)

Collision count is NOT computed here — it requires a Gazebo contact
sensor topic, which isn't in the two uploaded bot scripts. If you add
a contact/bumper plugin publishing to e.g. /bot1/bumper_contact and
/bot3/bumper_contact, add a subscription for it below following the
same pattern as status_cb.

Run this alongside both bot nodes during your trials:

    ros2 run <your_package> metrics_logger

or directly:

    python3 metrics_logger.py

It writes nav_metrics.csv (raw event log) in the current directory and
prints a summary table to the console on Ctrl+C.
"""

import csv
import time
from pathlib import Path
from collections import defaultdict

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

NAV_LOG_PATH = Path("nav_metrics.csv")
DEADLOCK_TIMEOUT_S = 30.0  # seconds a bot can sit in waiting_for_lot before it's counted as a deadlock

PLATFORM_BY_NAMESPACE = {
    "bot1": "groq",
    "bot3": "openrouter",
}


class MetricsLogger(Node):
    def __init__(self):
        super().__init__("metrics_logger")

        self._file = open(NAV_LOG_PATH, "a", newline="")
        self._writer = csv.writer(self._file)
        if NAV_LOG_PATH.stat().st_size == 0:
            self._writer.writerow(["timestamp", "namespace", "platform", "event", "lot"])
            self._file.flush()

        # per-namespace state for computing completion times / deadlocks
        self._heading_since = {}      # namespace -> (lot, t_start)
        self._waiting_since = {}      # namespace -> (lot, t_start)
        self._deadlock_count = defaultdict(int)
        self._completions = defaultdict(list)   # platform -> list of (lot, seconds, success_bool)

        for ns in PLATFORM_BY_NAMESPACE:
            self.create_subscription(
                String, f"/{ns}/lot_status",
                lambda msg, ns=ns: self._status_cb(ns, msg), 10,
            )

        self.create_timer(1.0, self._check_deadlocks)

        self.get_logger().info(
            "metrics_logger running — listening on "
            + ", ".join(f"/{ns}/lot_status" for ns in PLATFORM_BY_NAMESPACE)
        )

    def _log_event(self, ns, event, lot):
        platform = PLATFORM_BY_NAMESPACE.get(ns, ns)
        self._writer.writerow([time.time(), ns, platform, event, lot])
        self._file.flush()

    def _status_cb(self, ns, msg):
        data = msg.data
        platform = PLATFORM_BY_NAMESPACE.get(ns, ns)
        now = time.time()

        if data.startswith("heading_to:"):
            lot = data.split(":", 1)[1]
            self._heading_since[ns] = (lot, now)
            self._log_event(ns, "heading_to", lot)

        elif data.startswith("reached:"):
            lot = data.split(":", 1)[1]
            self._log_event(ns, "reached", lot)
            self._record_completion(ns, platform, lot, now, success=True)
            self._waiting_since.pop(ns, None)

        elif data.startswith("failed:"):
            lot = data.split(":", 1)[1]
            self._log_event(ns, "failed", lot)
            self._record_completion(ns, platform, lot, now, success=False)
            self._waiting_since.pop(ns, None)

        elif data.startswith("waiting_for_lot:"):
            lot = data.split(":", 1)[1]
            self._log_event(ns, "waiting_for_lot", lot)
            if ns not in self._waiting_since:
                self._waiting_since[ns] = (lot, now)

        elif data.startswith("stopped:"):
            self._log_event(ns, "stopped", "")
            self._waiting_since.pop(ns, None)

        elif data.startswith("unknown_lot:"):
            self._log_event(ns, "unknown_lot", data.split(":", 1)[1])

        elif data.startswith("canceled:"):
            self._log_event(ns, "canceled", data.split(":", 1)[1])

        elif data.startswith("waiting:"):
            self._log_event(ns, "waiting_between_legs", data.split(":", 1)[1])

    def _record_completion(self, ns, platform, lot, now, success):
        if ns in self._heading_since and self._heading_since[ns][0] == lot:
            _, t_start = self._heading_since.pop(ns)
            elapsed = now - t_start
            self._completions[platform].append((lot, elapsed, success))
        else:
            # reached/failed without a matching heading_to (e.g. logger
            # started mid-run) — still counts for success rate, just
            # not for completion time.
            self._completions[platform].append((lot, None, success))

    def _check_deadlocks(self):
        now = time.time()
        for ns, (lot, t_start) in list(self._waiting_since.items()):
            if now - t_start > DEADLOCK_TIMEOUT_S:
                self._deadlock_count[PLATFORM_BY_NAMESPACE.get(ns, ns)] += 1
                self._log_event(ns, "deadlock_flagged", lot)
                self.get_logger().warn(
                    f"[{ns}] waiting_for_lot '{lot}' exceeded {DEADLOCK_TIMEOUT_S:.0f}s — flagged as deadlock."
                )
                # remove so it isn't re-flagged every second; a fresh
                # waiting_for_lot message will re-arm this check.
                del self._waiting_since[ns]

    def print_summary(self):
        print("\n=== Table VI summary (from nav_metrics.csv) ===")
        for platform, records in self._completions.items():
            total = len(records)
            successes = sum(1 for _, _, ok in records if ok)
            times = [t for _, t, ok in records if ok and t is not None]
            avg_time = sum(times) / len(times) if times else float("nan")
            print(f"\nPlatform: {platform}")
            print(f"  Trials logged:        {total}")
            print(f"  Success rate:         {successes / total * 100:.1f}%" if total else "  Success rate:         n/a")
            print(f"  Avg completion time:  {avg_time:.1f}s" if times else "  Avg completion time:  n/a")
            print(f"  Deadlocks flagged:    {self._deadlock_count.get(platform, 0)}")

            per_lot = defaultdict(list)
            for lot, t, ok in records:
                per_lot[lot].append(ok)
            print("  Per-lot success rate:")
            for lot, oks in sorted(per_lot.items()):
                print(f"    {lot:8s}: {sum(oks)}/{len(oks)} ({sum(oks) / len(oks) * 100:.0f}%)")
        print("\n(Collision count and replanning-event count are not captured "
              "here — see the metrics_logger.py docstring for what to add.)\n")

    def destroy_node(self):
        self._file.close()
        super().destroy_node()


def main():
    rclpy.init()
    node = MetricsLogger()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.print_summary()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
