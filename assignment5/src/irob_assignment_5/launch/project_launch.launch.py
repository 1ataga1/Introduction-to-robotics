
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

use_sim_time = LaunchConfiguration('use_sim_time', default='true')

def generate_launch_description():
    pkg_dir = get_package_share_directory('irob_assignment_5')

    # Usa il file di parametri corretto
    #config_file = os.path.join(pkg_dir, 'config', 'goal_params_SM.yaml') - LEVEL E
    #config_file = os.path.join(pkg_dir, 'config', 'goal_params_BT.yaml') - LEVEL C
    config_file = os.path.join(pkg_dir, 'config', 'goal_params_BT_level_A.yaml') # - LEVEL A

    nodes_to_launch = [
        # Node(
        #      package='irob_assignment_5',
        #      executable='SM_students',
        #      name='SM_students_node',
        #      output='screen',
        #      emulate_tty=True
        # ),
        # Node(
        #      package='irob_assignment_5',
        #      executable='BT_students',
        #      name='BT_students_node',
        #      output='screen',
        #      emulate_tty=True
        # ), 
        Node(
            package='irob_assignment_5',
            executable='BT_studentsA',
            name='BT_students_nodeA',
            output='screen',
            emulate_tty=True
        ), 
        Node(
            package='irob_assignment_5',
            executable='goal_server',
            name='goal_service_node',
            output='screen',
            emulate_tty=True,
            parameters=[config_file, {'use_sim_time': True}]
        ),
        Node(
            package='irob_assignment_5',
            executable='activation_server',
            name='activation_server',
            output='screen',
            emulate_tty=True
        ),
        Node(
            package='irob_assignment_5',
            executable='at_goal_server',
            name='at_goal_service_node',
            output='screen',
            emulate_tty=True
        )
    ]
    return LaunchDescription(nodes_to_launch)