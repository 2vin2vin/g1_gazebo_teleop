#!/usr/bin/env python3

import rclpy
from rclpy.node import Node

from std_msgs.msg import String, Float64


FINGER_OPEN = {
    "left_hand_index_0_joint": 0.0,
    "left_hand_index_1_joint": 0.0,
    "left_hand_middle_0_joint": 0.0,
    "left_hand_middle_1_joint": 0.0,
    "left_hand_thumb_0_joint": 0.0,
    "left_hand_thumb_1_joint": 0.0,
    "left_hand_thumb_2_joint": 0.0,

    "right_hand_index_0_joint": 0.0,
    "right_hand_index_1_joint": 0.0,
    "right_hand_middle_0_joint": 0.0,
    "right_hand_middle_1_joint": 0.0,
    "right_hand_thumb_0_joint": 0.0,
    "right_hand_thumb_1_joint": 0.0,
    "right_hand_thumb_2_joint": 0.0,
}

FINGER_CLOSED = {
    "left_hand_index_0_joint": -0.5,
    "left_hand_index_1_joint": -0.5,
    "left_hand_middle_0_joint": -0.5,
    "left_hand_middle_1_joint": -0.5,
    "left_hand_thumb_0_joint": 0.5,
    "left_hand_thumb_1_joint": 0.5,
    "left_hand_thumb_2_joint": 0.5,

    "right_hand_index_0_joint": 0.5,
    "right_hand_index_1_joint": 0.5,
    "right_hand_middle_0_joint": 0.5,
    "right_hand_middle_1_joint": 0.5,
    "right_hand_thumb_0_joint": -0.5,
    "right_hand_thumb_1_joint": -0.5,
    "right_hand_thumb_2_joint": -0.5,
}


class G1HandController(Node):

    def __init__(self):
        super().__init__("g1_hand_controller")

        self.joint_publishers = {}

        for joint in FINGER_OPEN:

            self.joint_publishers[joint] = self.create_publisher(
                Float64,
                f"/g1/{joint}/cmd",
                10
            )

        self.subscription = self.create_subscription(
            String,
            "/g1/hand_command",
            self.command_callback,
            10
        )

        # Start with OPEN hands.
        self.publish_positions(FINGER_OPEN)

        self.get_logger().info("G1 hand controller started: OPEN")

    def publish_positions(self, positions):

        for joint, position in positions.items():

            msg = Float64()
            msg.data = float(position)

            self.joint_publishers[joint].publish(msg)

    def command_callback(self, msg):

        command = msg.data.lower().strip()

        if command == "open":

            self.publish_positions(FINGER_OPEN)

            self.get_logger().info("Opening hands")

        elif command == "close":

            self.publish_positions(FINGER_CLOSED)

            self.get_logger().info("Closing hands")

        else:

            self.get_logger().warning(
                f"Unknown hand command: {command}"
            )


def main(args=None):

    rclpy.init(args=args)

    node = G1HandController()

    rclpy.spin(node)

    node.destroy_node()

    rclpy.shutdown()


if __name__ == "__main__":
    main()