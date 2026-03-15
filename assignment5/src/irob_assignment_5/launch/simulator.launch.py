
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

TURTLEBOT3_MODEL = os.environ['TURTLEBOT3_MODEL']


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    world_file_name = 'turtlebot3_worlds/' + TURTLEBOT3_MODEL + '.model'
    #world_file_name = 'turtlebot3_houses/' + TURTLEBOT3_MODEL + '.model'
    #world_file_name = 'turtlebot3_autoraces/' + TURTLEBOT3_MODEL + '.model'
    
    world = os.path.join(get_package_share_directory('turtlebot3_gazebo'),
                         'worlds', world_file_name)
                         
    #world = "/home/parag/ros_as1/src/irob_assignment_5/maps/appartment.world"
    
    launch_file_dir = os.path.join(get_package_share_directory('turtlebot3_gazebo'), 'launch')
    pkg_gazebo_ros = get_package_share_directory('gazebo_ros')


    #pkg_irob_assignment_5 = "/home/parag/ros_as1_test/src/irob_assignment_5"
    pkg_irob_assignment_5 = get_package_share_directory('irob_assignment_5')
    pkg_slamtoolbox_ros = get_package_share_directory('slam_toolbox')

    # --- RViz Launch ---
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=[
            '-d', os.path.join(pkg_irob_assignment_5, 'rviz', 'view.rviz'),
            # '-s', os.path.join(pkg_irob_assignment_5, 'rviz', 'splash_screen.png')
        ],
        parameters=[{'use_sim_time': True}],
        output='screen'
    )

    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_gazebo_ros, 'launch', 'gzserver.launch.py')
            ),
            launch_arguments={'world': world}.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_gazebo_ros, 'launch', 'gzclient.launch.py')
            ),
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([launch_file_dir, '/robot_state_publisher.launch.py']),
            launch_arguments={'use_sim_time': use_sim_time}.items(),
        ),
        rviz,
        # IncludeLaunchDescription(      
        #     PythonLaunchDescriptionSource(
        #             os.path.join(pkg_slamtoolbox_ros, 'launch', 'online_async_launch.py')
        #         ),
        #         launch_arguments={'use_sim_time': use_sim_time}.items(),
        # ),
    ])
