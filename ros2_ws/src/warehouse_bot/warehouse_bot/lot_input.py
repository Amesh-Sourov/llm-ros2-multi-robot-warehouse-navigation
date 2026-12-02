#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

VALID = {"red", "green", "blue", "yellow", "origin"}


class LotInput(Node):
    def __init__(self):
        super().__init__('lot_input')
        self.pub = self.create_publisher(String, '/target_lot', 10)
        self.create_subscription(String, '/lot_status', self.status_cb, 10)
        self.get_logger().info(
            "Type a target (red/green/blue/yellow/origin), Enter to send, 'quit' to exit."
        )

    def status_cb(self, msg):
        data = msg.data
        if data.startswith("reached:"):
            print(f"\nConfirmed: robot has reached {data.split(':', 1)[1]}.\n")
        elif data.startswith("heading_to:"):
            print(f"\nHeading to {data.split(':', 1)[1]}.\n")
        elif data.startswith("unknown_lot:"):
            print(f"\nRejected unknown target: '{data.split(':', 1)[1]}'\n")
        elif data.startswith("failed:"):
            print(f"\nNav2 failed to reach {data.split(':', 1)[1]}.\n")

    def run(self):
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.0)
            try:
                cmd = input("Enter target: ").strip().lower()
            except EOFError:
                break
            if cmd == 'quit':
                break
            if cmd in VALID:
                self.pub.publish(String(data=cmd))
                self.get_logger().info(f"Target set: {cmd}")
            else:
                print("Invalid. Use: red, green, blue, yellow, origin")


def main():
    rclpy.init()
    node = LotInput()
    node.run()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
