#!/usr/bin/env python3

"""
    This node publishes the joint states to make a square trajectory with the SCARA's end-effector
"""

import rclpy
from rclpy.node import Node
import importlib

from sensor_msgs.msg import JointState
from std_srvs.srv import Empty
from kinematics_assignment.square_trajectory import SquareTrajectory
from kinematics_assignment import IK_functions


def main(args=None):
    rclpy.init(args=args)
    node = Node('scara_node')
    rate = node.create_rate(10.0)

    # the 4 vertices of the square
    vertices = [[0.27, -0.15, 0], [0.57, -0.15, 0.1], [0.57, 0.15, 0.1], [0.27, 0.15, 0]]
    # the name of the robot's base frame
    base_frame = 'base'
    trajectory_publisher = SquareTrajectory(node, vertices, base_frame)

    # the joint names of scara:
    joint_names = ['rotational1', 'rotational2', 'translation']
    # define the ros message for publishing the joint positions
    joint_msg = JointState()
    joint_msg.name = joint_names

    # define the ros topic where to publish the joints values
    topic_name = node.declare_parameter('topic_name', 'joint_states').get_parameter_value().string_value
    publisher = node.create_publisher(JointState, topic_name, 10)

    def restart(req, res):
        importlib.reload(IK_functions)
        trajectory_publisher.restart()
        trajectory_publisher.publish_path()
        rate.sleep()
        return res

    node.create_service(Empty, 'restart', restart)

    restart(None, Empty.Response())

    while rclpy.ok():
        # get the current point in the trajectory
        point = trajectory_publisher.get_point()
        if point is not None:
            # get the IK solution for this point
            q = IK_functions.x (point)
            # publish this solution
            joint_msg.header.stamp = node.get_clock().now().to_msg()
            joint_msg.position = q
            publisher.publish(joint_msg)

        # publish the path to be visualized in rviz
        trajectory_publisher.publish_path()
        rate.sleep()

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
