#!/usr/bin/env python3
"""
dynamic_obstacles_mover.py

Drives the 3 moving crates in warehouse.sdf (dynamic_obstacle_1/2/3) back
and forth so they act as genuine moving obstacles. Each one patrols along
a straight line and reverses direction on a timer.

Each obstacle's Gazebo VelocityControl topic is model-scoped by gz-sim
(relative <topic> in the SDF plugin -> /model/<model_name>/cmd_vel), and
that needs a matching ros_gz_bridge entry (in spawn_multi_launch.py) to
reach it from ROS 2 as /dynamic_obstacle_N/cmd_vel.

This version logs on startup whether each publisher actually has a
subscriber on the ROS side (i.e. whether the bridge is alive) and logs a
periodic heartbeat, so if nothing moves you can immediately tell whether
the problem is this node, the bridge, or the gz-side plugin.
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist

# (topic_name, speed, period_seconds) -- period is how long it drives one
# direction before reversing. Different periods so the 3 obstacles don't
# all flip direction in sync (more realistic, and a better avoidance test).
PATROL_CONFIG = [
    ("/dynamic_obstacle_1/cmd_vel", 0.25, 6.0),
    ("/dynamic_obstacle_2/cmd_vel", 0.2, 8.0),
    ("/dynamic_obstacle_3/cmd_vel", 0.3, 5.0),
]


class DynamicObstaclesMover(Node):
    def __init__(self):
        super().__init__('dynamic_obstacles_mover')
        self.publishers_list = []
        self.directions = []
        self.timers_elapsed = []

        for topic, speed, period in PATROL_CONFIG:
            pub = self.create_publisher(Twist, topic, 10)
            self.publishers_list.append((pub, speed, period, topic))
            self.directions.append(1)
            self.timers_elapsed.append(0.0)

        self.dt = 0.1
        self._tick_count = 0
        self.create_timer(self.dt, self.tick)
        self.create_timer(3.0, self._check_subscribers)

        self.get_logger().info(
            f"Patrolling {len(PATROL_CONFIG)} dynamic obstacles: "
            + ", ".join(t for _, _, _, t in self.publishers_list)
        )

    def _check_subscribers(self):
        # Belt-and-suspenders: tells you whether anything is actually
        # listening on each cmd_vel topic (i.e. whether the ros_gz_bridge
        # entry exists and is up). 0 subscribers here almost always means
        # the bridge topic name doesn't match what gz-sim actually exposed.
        for pub, _, _, topic in self.publishers_list:
            n = pub.get_subscription_count()
            if n == 0:
                self.get_logger().warn(
                    f"{topic}: 0 subscribers — nothing is listening. "
                    f"Check ros_gz_bridge is running and its gz-side topic "
                    f"name for this model actually matches (verify with "
                    f"'gz topic -l | grep dynamic_obstacle')."
                )
            else:
                self.get_logger().info(f"{topic}: {n} subscriber(s), OK.")

    def tick(self):
        self._tick_count += 1
        for i, (pub, speed, period, topic) in enumerate(self.publishers_list):
            self.timers_elapsed[i] += self.dt
            if self.timers_elapsed[i] >= period:
                self.timers_elapsed[i] = 0.0
                self.directions[i] *= -1
                self.get_logger().info(
                    f"{topic}: reversing, now direction={self.directions[i]}"
                )

            msg = Twist()
            msg.linear.x = speed * self.directions[i]
            pub.publish(msg)

        # heartbeat every ~5s so you know the timer loop itself is alive
        if self._tick_count % 50 == 0:
            self.get_logger().info(
                f"heartbeat: tick {self._tick_count}, still publishing."
            )


def main():
    rclpy.init()
    node = DynamicObstaclesMover()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
