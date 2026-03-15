#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from sensor_msgs.msg import LaserScan
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
import numpy as np
import math


class ExplorerNode(Node):
    def __init__(self):
        super().__init__('explorer')

        # Map subscription
        self.map_subscription = self.create_subscription(
            OccupancyGrid,
            '/map',
            self.map_callback,
            10
        )

        # Pose subscription
        self.pose_subscription = self.create_subscription(
            PoseWithCovarianceStamped,
            '/amcl_pose',
            self.pose_callback,
            10
        )

        # Laser scan subscription (NUOVO)
        self.scan_subscription = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            10
        )

        # Navigation client
        self.nav_client = ActionClient(self, NavigateToPose, '/navigate_to_pose')

        # Stato
        self.visited_frontiers = set()
        self.map_data = None
        self.exploration_grid = None  # NUOVO: griglia separata per l'esplorazione
        self.robot_position = (0, 0)
        self.robot_pose = None  # NUOVO: serve per scan_callback
        self.navigating = False
        self.nav_ready = False
        self.startup_attempts = 0

        self.get_logger().info("Waiting for navigation action server (startup)...")
        
        # Timer per controllare se nav è pronto
        self.nav_check_timer = self.create_timer(1.0, self.check_nav_ready)
        
        # Timer per esplorazione (partirà solo quando nav_ready = True)
        self.exploration_timer = self.create_timer(2.0, self.explore)

        self.get_logger().info('Explorer node initialized')

    def check_nav_ready(self):
        """Controlla periodicamente se il navigation server è pronto"""
        if self.nav_ready:
            return
        
        self.startup_attempts += 1
        
        if self.nav_client.server_is_ready():
            self.nav_ready = True
            self.get_logger().info('Navigation action server is ready!')
            self.nav_check_timer.cancel()
        elif self.startup_attempts > 60:  # 60 secondi
            self.get_logger().error('Navigation server timeout! Check if Nav2 is running properly.')
            self.get_logger().error('Error seen: bt_navigator failed to load XML file')
        elif self.startup_attempts % 10 == 0:
            self.get_logger().info(f'Still waiting for navigation server... ({self.startup_attempts}s)')

    def map_callback(self, msg):
        self.map_data = msg
        width = msg.info.width
        height = msg.info.height
        
        # NUOVO: Inizializza o ridimensiona la griglia di esplorazione
        if self.exploration_grid is None:
            # Prima volta: inizializza tutto a -1 (sconosciuto)
            self.exploration_grid = np.full((height, width), -1, dtype=np.int8)
            self.get_logger().info(f'Initialized exploration grid: {height}x{width}')
        elif self.exploration_grid.shape != (height, width):
            # La mappa è cambiata di dimensione (SLAM dinamico)
            self.get_logger().info(f'Map resized from {self.exploration_grid.shape} to ({height}, {width})')
            
            # Crea una nuova griglia con le nuove dimensioni
            new_grid = np.full((height, width), -1, dtype=np.int8)
            
            # Copia i dati vecchi nelle posizioni corrispondenti
            old_h, old_w = self.exploration_grid.shape
            copy_h = min(old_h, height)
            copy_w = min(old_w, width)
            new_grid[:copy_h, :copy_w] = self.exploration_grid[:copy_h, :copy_w]
            
            self.exploration_grid = new_grid
        
        # Aggiorna con i dati dalla mappa SLAM
        slam_grid = np.array(msg.data, dtype=np.int8).reshape((height, width))
        
        # Aggiorna solo le celle note dalla mappa SLAM
        known_mask = slam_grid != -1
        self.exploration_grid[known_mask] = slam_grid[known_mask]

    def pose_callback(self, msg):
        if self.map_data is None:
            return
        
        self.robot_pose = msg.pose.pose  # NUOVO: salva la pose completa
        
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        resolution = self.map_data.info.resolution
        origin = self.map_data.info.origin
        col = int((x - origin.position.x) / resolution)
        row = int((y - origin.position.y) / resolution)
        self.robot_position = (row, col)

    # NUOVO: Callback per il laser scan
    def scan_callback(self, msg: LaserScan):
        if self.map_data is None or self.robot_pose is None or self.exploration_grid is None:
            return

        resolution = self.map_data.info.resolution
        origin = self.map_data.info.origin
        robot_x = self.robot_pose.position.x
        robot_y = self.robot_pose.position.y
        
        # Ottieni l'orientamento del robot (yaw)
        q = self.robot_pose.orientation
        siny_cosp = 2 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z)
        robot_yaw = math.atan2(siny_cosp, cosy_cosp)

        # Processa ogni raggio laser
        angle = robot_yaw + msg.angle_min
        for r in msg.ranges:
            if msg.range_min < r < msg.range_max:
                # Calcola dove c'è l'ostacolo
                obs_x = robot_x + r * math.cos(angle)
                obs_y = robot_y + r * math.sin(angle)
                
                # Converti in coordinate griglia
                col = int((obs_x - origin.position.x) / resolution)
                row = int((obs_y - origin.position.y) / resolution)
                
                # Marca l'ostacolo
                if 0 <= row < self.exploration_grid.shape[0] and 0 <= col < self.exploration_grid.shape[1]:
                    self.exploration_grid[row, col] = 100  # Occupato
                
                # Marca come libere le celle tra robot e ostacolo (ray tracing)
                self.mark_free_cells(robot_x, robot_y, obs_x, obs_y, resolution, origin)
            
            elif r >= msg.range_max:
                # Se raggiunge il range massimo, marca come libero fino a quel punto
                max_x = robot_x + msg.range_max * math.cos(angle)
                max_y = robot_y + msg.range_max * math.sin(angle)
                self.mark_free_cells(robot_x, robot_y, max_x, max_y, resolution, origin)
            
            angle += msg.angle_increment

    # NUOVO: Ray tracing per marcare celle libere
    def mark_free_cells(self, x1, y1, x2, y2, resolution, origin):
        """Marca come libere le celle lungo una linea (algoritmo di Bresenham)"""
        # Converti coordinate mondo in griglia
        col1 = int((x1 - origin.position.x) / resolution)
        row1 = int((y1 - origin.position.y) / resolution)
        col2 = int((x2 - origin.position.x) / resolution)
        row2 = int((y2 - origin.position.y) / resolution)
        
        # Ottieni tutti i punti sulla linea
        points = self.bresenham_line(row1, col1, row2, col2)
        
        # Marca come libere tutte le celle (tranne l'ultima che è l'ostacolo)
        for row, col in points[:-1]:
            if 0 <= row < self.exploration_grid.shape[0] and 0 <= col < self.exploration_grid.shape[1]:
                # Marca come libero solo se era sconosciuto
                if self.exploration_grid[row, col] == -1:
                    self.exploration_grid[row, col] = 0

    # NUOVO: Algoritmo di Bresenham
    def bresenham_line(self, r1, c1, r2, c2):
        """Algoritmo di Bresenham per ottenere tutti i punti di una linea"""
        points = []
        dr = abs(r2 - r1)
        dc = abs(c2 - c1)
        sr = 1 if r1 < r2 else -1
        sc = 1 if c1 < c2 else -1
        err = dr - dc
        
        r, c = r1, c1
        while True:
            points.append((r, c))
            if r == r2 and c == c2:
                break
            e2 = 2 * err
            if e2 > -dc:
                err -= dc
                r += sr
            if e2 < dr:
                err += dr
                c += sc
        
        return points

    def navigate_to(self, x, y):
        goal_pose = PoseStamped()
        goal_pose.header.frame_id = 'map'
        goal_pose.header.stamp = self.get_clock().now().to_msg() 

        goal_pose.pose.position.x = x
        goal_pose.pose.position.y = y
        goal_pose.pose.orientation.w = 1.0

        nav_goal = NavigateToPose.Goal()
        nav_goal.pose = goal_pose

        self.get_logger().info(f'Navigating to ({x:.2f}, {y:.2f})')
        self.navigating = True

        send_goal_future = self.nav_client.send_goal_async(nav_goal)
        send_goal_future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        goal_handle = future.result()

        if not goal_handle.accepted:
            self.get_logger().warn('Navigation goal rejected!')
            self.navigating = False
            return

        self.get_logger().info('Navigation goal accepted')
        get_result_future = goal_handle.get_result_async()
        get_result_future.add_done_callback(self.navigation_complete_callback)

    def navigation_complete_callback(self, future):
        result = future.result().result
        status = future.result().status
        
        status_messages = {
            1: "PENDING",
            2: "ACTIVE",
            3: "PREEMPTED",
            4: "SUCCEEDED",
            5: "ABORTED",
            6: "REJECTED",
            7: "PREEMPTING",
            8: "RECALLING",
            9: "RECALLED",
            10: "LOST"
        }

        status_name = status_messages.get(status, f"UNKNOWN({status})")

        if status == 4:
            self.get_logger().info('Navigation succeeded!')
        else:
            self.get_logger().warn(f'Navigation failed with status: {status} ({status_name})')
            if hasattr(result, 'error_code'):
                self.get_logger().warn(f'Error code: {result.error_code}')
            if hasattr(result, 'error_msg'):
                self.get_logger().warn(f'Error message: {result.error_msg}')

        self.navigating = False

    def find_frontiers(self, map_array):
        """Trova frontiere: celle libere (0) adiacenti a celle sconosciute (-1)"""
        frontiers = []
        height, width = map_array.shape
        neighbors = [(-1, -1), (-1, 0), (-1, 1), (0, -1), (0, 1), (1, -1), (1, 0), (1, 1)]

        for row in range(1, height - 1):
            for col in range(1, width - 1):
                if map_array[row, col] == 0:  # cella libera
                    for dr, dc in neighbors:
                        if map_array[row + dr, col + dc] == -1:  # cella sconosciuta
                            frontiers.append((row, col))
                            break
        return frontiers

    def choose_frontier(self, frontiers):
        if not frontiers:
            return None

        robot_row, robot_col = self.robot_position
        best_frontier = None
        min_distance = float('inf')

        for frontier in frontiers:
            if frontier in self.visited_frontiers:
                continue

            row, col = frontier
            distance = np.sqrt((row - robot_row)**2 + (col - robot_col)**2)

            if distance < min_distance:
                min_distance = distance
                best_frontier = frontier

        if best_frontier is not None:
            self.visited_frontiers.add(best_frontier)

        return best_frontier

    def explore(self):
        if not self.nav_ready:
            return  # Aspetta che nav sia pronto
            
        if self.map_data is None or self.navigating or self.exploration_grid is None:
            return

        # MODIFICATO: usa exploration_grid invece di map_data
        frontiers = self.find_frontiers(self.exploration_grid)
        
        if not frontiers:
            self.get_logger().info('No more frontiers found. Exploration complete!')
            
            # Salva la mappa finale
            save_path = '/home/m/a/mazzani/ros_ws/src/assign_5_IROB_pk/src/irob_assignment_5/maps_saved/exploration_map.npy'
            np.save(save_path, self.exploration_grid)
            
            # Salva anche in formato testo per visualizzare facilmente
            txt_path = save_path.replace('.npy', '.txt')
            np.savetxt(txt_path, self.exploration_grid, fmt='%d')
            
            # Statistiche
            unknown = np.sum(self.exploration_grid == -1)
            free = np.sum(self.exploration_grid == 0)
            occupied = np.sum(self.exploration_grid == 100)
            total = self.exploration_grid.size
            
            self.get_logger().info(f'Map saved to {save_path}')
            self.get_logger().info(f'Statistics:')
            self.get_logger().info(f'  Unknown: {unknown} cells ({100*unknown/total:.1f}%)')
            self.get_logger().info(f'  Free: {free} cells ({100*free/total:.1f}%)')
            self.get_logger().info(f'  Occupied: {occupied} cells ({100*occupied/total:.1f}%)')
            return

        self.get_logger().info(f'Found {len(frontiers)} frontiers')
        chosen_frontier = self.choose_frontier(frontiers)
        
        if chosen_frontier is None:
            self.get_logger().info('No suitable frontier found (all visited)')
            return

        # Converti coordinate griglia in mondo reale
        row, col = chosen_frontier
        resolution = self.map_data.info.resolution
        origin = self.map_data.info.origin
        x = col * resolution + origin.position.x
        y = row * resolution + origin.position.y

        self.get_logger().info(f'Selected frontier at grid ({row}, {col}) -> world ({x:.2f}, {y:.2f})')
        self.navigate_to(x, y)


def main(args=None):
    rclpy.init(args=args)
    explorer = ExplorerNode()
    try:
        rclpy.spin(explorer)
    except KeyboardInterrupt:
        explorer.get_logger().info('Explorer interrupted by user')
    finally:
        explorer.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()