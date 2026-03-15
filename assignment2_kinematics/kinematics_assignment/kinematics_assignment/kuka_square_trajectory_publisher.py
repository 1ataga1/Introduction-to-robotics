#!/usr/bin/env python3

"""
    This file publishes a square trajectory for the KUKA
"""

import rclpy
from rclpy.node import Node

from kinematics_assignment.scara_square_trajectory_publisher import SquareTrajectoryPublisher

def main(args=None):
    rclpy.init(args=args)
    node = Node('trajectory_publisher')
    rate = node.create_rate(10.0)

    topic_name = node.declare_parameter('topic_name', 'controller/joint_states').get_parameter_value().string_value

    trajectory_publisher = SquareTrajectoryPublisher(node)
    trajectory_publisher.set_topic_name(topic_name)
    trajectory_publisher._joint_names = [
        'lwr_a1_joint', 'lwr_a2_joint', 'lwr_e1_joint',
        'lwr_a3_joint', 'lwr_a4_joint', 'lwr_a5_joint', 'lwr_a6_joint'
    ]

    trajectory_publisher._path.header.frame_id = 'lwr_base_link'

    while rclpy.ok():
        trajectory_publisher.publish_path()
        trajectory_publisher.execute_step()
        rate.sleep()

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
