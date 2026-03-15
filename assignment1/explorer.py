#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import ReentrantCallbackGroup

import numpy as np
import math
from typing import List, Tuple, Optional

# ROS 2 message types
from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action.client import ClientGoalHandle

""" In questo nodo io ho due "sottonodi": il primo e un nodo subscriber alla mappa che prende la mappa
e le posizoni mentre il secondo e un nodo action che si iscrive a nav2 che permette di sapere dove
si sta andando.  """

class ExplorerNode(Node):
    """
    ROS 2 node that implements autonomous exploration behavior for a robot.
    The robot explores unknown areas by finding frontiers and navigating to them.
    """

    def __init__(self):
        super().__init__('explorer')
        print("entrato in init")

        # Initialize class variables
        self.map_data = None
        self.robot_pose = None
        self.visited_frontiers = []
        self.current_goal_handle = None
        self.exploring = False

        # Create callback group for concurrent callbacks
        self.callback_group = ReentrantCallbackGroup()

        # Subscribe to map topic
        self.map_subscriber = self.create_subscription(
            OccupancyGrid,
            '/map',
            self.map_callback,
            10,
            callback_group=self.callback_group
        )

        # Subscribe to robot pose topic (AMCL pose)
        self.pose_subscriber = self.create_subscription(
            PoseWithCovarianceStamped,
            '/amcl_pose',
            self.pose_callback,
            10,
            callback_group=self.callback_group
        )

        # Create action client for navigation
        self.nav_client = ActionClient(
            self,
            NavigateToPose,
            '/navigate_to_pose',
            callback_group=self.callback_group
        )

        # Wait for action server to be available
        self.get_logger().info('Waiting for navigation action server...')
        self.nav_client.wait_for_server()
        self.get_logger().info('Navigation action server available!')

        # Create timer for exploration loop (every 5 seconds)
        self.exploration_timer = self.create_timer(
            5.0,
            self.explore,
            callback_group=self.callback_group
        )

        self.get_logger().info('Explorer node initialized!')

    def map_callback(self, msg: OccupancyGrid):
        """
        Callback function for map updates.
        Stores the received occupancy grid for frontier detection.
        """
        self.map_data = msg
        self.get_logger().debug('Map data received and stored')

    def pose_callback(self, msg: PoseWithCovarianceStamped):
        """
        Callback function for robot pose updates.
        Stores the current robot position for navigation planning.
        """
        self.robot_pose = msg.pose.pose
        self.get_logger().debug(f'Robot pose updated: ({self.robot_pose.position.x:.2f}, {self.robot_pose.position.y:.2f})')

    def explore(self):
        """
        Main exploration loop called periodically by timer.
        Finds frontiers and navigates to the most suitable one.
        """
        self.get_logger().info('Nexplorer')
        # Skip if already navigating or no map data available
        if self.exploring or self.map_data is None or self.robot_pose is None:
            return

        self.get_logger().info('Starting exploration cycle...')

        # Convert occupancy grid to 2D numpy array
        width = self.map_data.info.width
        height = self.map_data.info.height

        # Reshape the 1D array into 2D grid
        grid = np.array(self.map_data.data).reshape((height, width))

        # Find frontiers in the map
        frontiers = self.find_frontiers(grid)

        if not frontiers:
            self.get_logger().info('No more frontiers found. Exploration complete!')
            return

        self.get_logger().info(f'Found {len(frontiers)} frontiers')

        # Choose the best frontier to explore
        target_frontier = self.choose_frontier(frontiers)

        if target_frontier is None:
            self.get_logger().info('No suitable frontier found')
            return

        # Convert grid coordinates to world coordinates
        world_x, world_y = self.grid_to_world(target_frontier[0], target_frontier[1])

        self.get_logger().info(f'Selected frontier at grid ({target_frontier[0]}, {target_frontier[1]}) -> world ({world_x:.2f}, {world_y:.2f})')

        # Navigate to the selected frontier
        self.navigate_to(world_x, world_y)

    def find_frontiers(self, grid: np.ndarray) -> List[Tuple[int, int]]:
        """
        Find frontier cells in the occupancy grid.
        Frontiers are free cells (value 0) that border unknown cells (value -1).

        Args:
            grid: 2D numpy array representing the occupancy grid

        Returns:
            List of (x, y) tuples representing frontier cell coordinates
        """
        frontiers = []
        height, width = grid.shape

        # Define 8-connectivity neighbors (including diagonals)
        neighbors = [(-1, -1), (-1, 0), (-1, 1), (0, -1), (0, 1), (1, -1), (1, 0), (1, 1)]

        for y in range(1, height - 1):  # Skip border cells
            for x in range(1, width - 1):
                # Check if current cell is free space (value 0)
                if grid[y, x] == 0:
                    # Check if any neighbor is unknown (value -1)
                    is_frontier = False
                    for dy, dx in neighbors:
                        neighbor_y, neighbor_x = y + dy, x + dx
                        if 0 <= neighbor_y < height and 0 <= neighbor_x < width:
                            if grid[neighbor_y, neighbor_x] == -1:
                                is_frontier = True
                                break

                    if is_frontier:
                        frontiers.append((x, y))  # Note: x, y order for consistency

        return frontiers

    def choose_frontier(self, frontiers: List[Tuple[int, int]]) -> Optional[Tuple[int, int]]:
        """
        Choose the best frontier to explore next.
        Selects the closest frontier that hasn't been visited recently.

        Args:
            frontiers: List of frontier coordinates

        Returns:
            Selected frontier coordinates or None if no suitable frontier found
        """
        if not frontiers:
            return None

        # Get robot position in grid coordinates
        robot_grid_x, robot_grid_y = self.world_to_grid(
            self.robot_pose.position.x,
            self.robot_pose.position.y
        )

        best_frontier = None
        # inifinto matematico -> il numero piu grande pensabile quindi ogni distanza sara sempre minore rispetto a infinito
        min_distance = float('inf')

        # Filter out recently visited frontiers and find the closest one
        for frontier in frontiers:
            # Skip if this frontier was recently visited
            if self.is_recently_visited(frontier):
                continue

            # Calculate distance to frontier
            dx = frontier[0] - robot_grid_x
            dy = frontier[1] - robot_grid_y
            distance = math.sqrt(dx * dx + dy * dy)

            if distance < min_distance:
                min_distance = distance
                best_frontier = frontier

        return best_frontier


#questa funzione non e richiesta ma puo essere utile perche permette di spostare il robot
    def is_recently_visited(self, frontier: Tuple[int, int]) -> bool:
        """
        Check if a frontier was recently visited.

        Args:
            frontier: Frontier coordinates to check

        Returns:
            True if frontier was recently visited, False otherwise
        """
        # Consider a frontier "recently visited" if it's within 5 grid cells of a previous target
        for visited in self.visited_frontiers:
            dx = frontier[0] - visited[0]
            dy = frontier[1] - visited[1]
            distance = math.sqrt(dx * dx + dy * dy)
            if distance < 5.0:  # 5 grid cells threshold
                return True
        return False

# trasforma le coordinate da 2d a e 3d
    def grid_to_world(self, grid_x: int, grid_y: int) -> Tuple[float, float]:
        """
        Convert grid coordinates to world coordinates.

        Args:
            grid_x: Grid x coordinate
            grid_y: Grid y coordinate

        Returns:
            Tuple of (world_x, world_y) coordinates
        """
        resolution = self.map_data.info.resolution
        origin_x = self.map_data.info.origin.position.x
        origin_y = self.map_data.info.origin.position.y

        world_x = origin_x + (grid_x + 0.5) * resolution
        world_y = origin_y + (grid_y + 0.5) * resolution

        return world_x, world_y

    def world_to_grid(self, world_x: float, world_y: float) -> Tuple[int, int]:
        """
        Convert world coordinates to grid coordinates.

        Args:
            world_x: World x coordinate
            world_y: World y coordinate

        Returns:
            Tuple of (grid_x, grid_y) coordinates
        """
        resolution = self.map_data.info.resolution
        origin_x = self.map_data.info.origin.position.x
        origin_y = self.map_data.info.origin.position.y

        grid_x = int((world_x - origin_x) / resolution)
        grid_y = int((world_y - origin_y) / resolution)

        return grid_x, grid_y

    def navigate_to(self, x: float, y: float):
        """
        Send navigation goal to the robot.

        Args:
            x: Target x coordinate in world frame
            y: Target y coordinate in world frame
        """
        # Create goal pose
        goal_pose = PoseStamped()
        goal_pose.header.frame_id = 'map'
        goal_pose.header.stamp = self.get_clock().now().to_msg()
        goal_pose.pose.position.x = x
        goal_pose.pose.position.y = y
        goal_pose.pose.position.z = 0.0
        goal_pose.pose.orientation.w = 1.0  # No specific orientation required

        # Create navigation goal
        nav_goal = NavigateToPose.Goal()
        nav_goal.pose = goal_pose

        # Set exploring flag
        self.exploring = True

        # Add current target to visited list
        grid_x, grid_y = self.world_to_grid(x, y)
        self.visited_frontiers.append((grid_x, grid_y))

        # Send goal
        self.get_logger().info(f'Sending navigation goal to ({x:.2f}, {y:.2f})')
        future = self.nav_client.send_goal_async(nav_goal)
        future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        """
        Callback for navigation goal response.
        Sets up result monitoring if goal is accepted.
        """
        goal_handle: ClientGoalHandle = future.result()

        if not goal_handle.accepted:
            self.get_logger().warn('Navigation goal rejected!')
            self.exploring = False
            return

        self.get_logger().info('Navigation goal accepted')
        self.current_goal_handle = goal_handle

        # Monitor goal completion
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.navigation_complete_callback)

    def navigation_complete_callback(self, future):
        """
        Callback for navigation completion.
        Logs the result and resets exploration state.
        """
        result = future.result().result
        status = future.result().status

        if status == 4:  # SUCCEEDED
            self.get_logger().info('Navigation succeeded!')
        else:
            self.get_logger().warn(f'Navigation failed with status: {status}')

        # Reset exploration state
        self.exploring = False
        self.current_goal_handle = None

        # Clean up old visited frontiers (keep only last 10)
        if len(self.visited_frontiers) > 10:
            self.visited_frontiers = self.visited_frontiers[-10:]


def main(args=None):
    """
    Main function to run the explorer node.
    """
    rclpy.init(args=args)

    # Create explorer node
    explorer = ExplorerNode()

    # Use multi-threaded executor for concurrent callbacks
    executor = MultiThreadedExecutor()

    try:
        # Spin the node
        rclpy.spin(explorer, executor=executor)
    except KeyboardInterrupt:
        explorer.get_logger().info('Explorer node interrupted by user')
    finally:
        # Clean up
        explorer.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
