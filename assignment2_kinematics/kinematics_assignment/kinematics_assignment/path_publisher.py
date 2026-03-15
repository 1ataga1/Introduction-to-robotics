#!/usr/bin/env python3

"""
    This node publishes the desired path for the SCARA robot
"""

import rclpy
from rclpy.node import Node
from kinematics_assignment.scara_square_trajectory_publisher import SquareTrajectoryPublisher

def main(args=None):
    rclpy.init(args=args)
    node = Node('path_publisher')
    rate = node.create_rate(10.0)

    trajectory_publisher = SquareTrajectoryPublisher(node)

    while rclpy.ok():
        trajectory_publisher.publish_path()
        rate.sleep()

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
