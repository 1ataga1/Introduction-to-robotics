#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
import numpy as np


class ExplorerNode(Node):
    def __init__(self):
        super().__init__('explorer')

        #mappa mi serve per capire com'è fatto il mondo, pose la posizione in tempo reale del robot
        #tutte le volte che arriva un messaggio (ho una cosa massima di 10 messaggi) viene chiamata la callback
        # Map subscription
        self.map_subscription = self.create_subscription(
            OccupancyGrid,
            '/map',
            self.map_callback,
            10 # non si sa cosa succede quando si superano i 10 messaggi potrebbero essere eliminati ma dipende dal sistema che decide anche con quale criterio farlo
        )

        # Pose subscription (per posizione reale del robot)
        self.pose_subscription = self.create_subscription(
            PoseWithCovarianceStamped,
            '/amcl_pose', #topic che in tempo reale ti restituisce la posizione del robot 
            self.pose_callback,
            10
        )

        # Navigation client
        self.nav_client = ActionClient(self, NavigateToPose, '/navigate_to_pose')

        # Stato
        self.visited_frontiers = set()
        self.map_data = None
        self.robot_position = (0, 0)
        self.navigating = False  # gestisco un solo goal alla volta quando diventa true vuol dire che sto navigando

        self.get_logger().info("Waiting for navigation action server (startup)...")
        self.nav_client.wait_for_server()
        self.get_logger().info("Navigation action server ready")

        # Timer, sarebbe 5 secondi ne ho messo 1 perché non avevo pazienza
        self.exploration_timer = self.create_timer(1.0, self.explore)

        self.get_logger().info('Explorer node initialized')

    def map_callback(self, msg): #ogni volta che arriva una nuova mappa viene salvata 
        self.map_data = msg # il messaggio che arriva dalla mappa è un poseStamped

    def pose_callback(self, msg): #converte la posizione del robot in coordinate di griglia attraverso il messaggio ricevuto da pose 
        if self.map_data is None:  # la mappa deve essere arrivata prima di prendere la posizione
            return
        x = msg.pose.pose.position.x #il messaggio che arriva dalla pose è un PoseWithCovarianceStamped
        y = msg.pose.pose.position.y
        resolution = self.map_data.info.resolution
        origin = self.map_data.info.origin
        col = int((x - origin.position.x) / resolution)
        row = int((y - origin.position.y) / resolution)
        self.robot_position = (row, col)

    #crea un goal e usa navigate_to per arrivarci
    def navigate_to(self, x, y):
        goal_pose = PoseStamped() #crea un messaggio di tipo PoseStamped da mandare alla mappa
        #dice che il goal è nella mappa e il momento in cui viene fatto in modo tale che la mappa non usi un goal vecchio (non strettamente necessario)
        goal_pose.header.frame_id = 'map'
        goal_pose.header.stamp = self.get_clock().now().to_msg() 

        goal_pose.pose.position.x = x
        goal_pose.pose.position.y = y
        goal_pose.pose.orientation.w = 1.0 # orientamento neutro

        nav_goal = NavigateToPose.Goal()
        nav_goal.pose = goal_pose

        self.get_logger().info(f'Navigating to ({x:.2f}, {y:.2f})')
        self.navigating = True  # blocca altri goal

        send_goal_future = self.nav_client.send_goal_async(nav_goal)
        send_goal_future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        goal_handle = future.result()

        if not goal_handle.accepted:
            self.get_logger().warn('Navigation goal rejected!')
            self.navigating = False
            return

        self.get_logger().info('Navigation goal accepted')
        get_result_future = goal_handle.get_result_async() #mando il messsaggio in maniera asincrona e mi registro alla callback
        get_result_future.add_done_callback(self.navigation_complete_callback) #quando arriva il risultato viene chiamata questa callback e il risultato viene passato come argomento (future)

    #aspetta che il robot arrivi a destinazione e controlla se è andato tutto bene
    def navigation_complete_callback(self, future):
        result = future.result().result
        status = future.result().status
        #messaggi per debug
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
            if hasattr(result, 'error_code'): #controllo se c'è l'errore (fa il controllo di stringa quindi cerca se ci sono quelle parole)
                self.get_logger().warn(f'Error code: {result.error_code}')
            if hasattr(result, 'error_msg'): #controllo se c'è l'errore (fa il controllo di stringa quindi cerca se ci sono quelle parole)
                self.get_logger().warn(f'Error message: {result.error_msg}')

        self.navigating = False  # sblocca nuovi goal

    
    #ritorna una lista di frontienre trovate nella mappa poi choose frontier sceglie quella più vicina
    def find_frontiers(self, map_array): #frontiera = cella libera adiacente a una sconosciuta
        frontiers = []
        height, width = map_array.shape
        #prende le 8 celle adiacenti
        neighbors = [(-1, -1), (-1, 0), (-1, 1), (0, -1), (0, 1), (1, -1), (1, 0), (1, 1)]

        #cerca una cella libera (0) adiacente a una sconosciuta (-1)
        for row in range(1, height - 1):
            for col in range(1, width - 1):
                if map_array[row, col] == 0: # cella libera
                    for dr, dc in neighbors: #cerca tra le 8 celle adiacenti se c'è una cella sconosciuta 
                        if map_array[row + dr, col + dc] == -1: # cella sconosciuta
                            frontiers.append((row, col))
                            break
        return frontiers

    #sceglie il fronte più vicino che non è stato ancora visitato
    def choose_frontier(self, frontiers):
        if not frontiers:
            return None

        robot_row, robot_col = self.robot_position
        best_frontier = None # solo row e col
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

    #cerca continuamente nuove frontiere e manda il robot ad esplorarle ongni secondo 
    def explore(self):
        if self.map_data is None or self.navigating:
            return

        width = self.map_data.info.width
        height = self.map_data.info.height
        map_array = np.array(self.map_data.data).reshape((height, width))

        frontiers = self.find_frontiers(map_array)
        if not frontiers:
            self.get_logger().info('No more frontiers found. Exploration complete!')
            # Convert occupancy grid 1D list to 2D numpy array
            width = self.map_data.info.width
            height = self.map_data.info.height
            grid = np.array(self.map_data.data).reshape((height, width))
            
            # Salva il file finale
            save_path = '/home/m/a/mazzani/ros_ws/src/assign_5_IROB_pk/src/irob_assignment_5/maps_saved/map_final.npy'
            np.savetxt(save_path, grid)
            
            self.get_logger().info(f'Map saved to {save_path}')
            return

        self.get_logger().info(f'Found {len(frontiers)} frontiers')
        chosen_frontier = self.choose_frontier(frontiers)
        if chosen_frontier is None:
            self.get_logger().info('No suitable frontier found (all visited)')
            return

        #rimetto le coordinate di griglia in coordinate del mondo reale
        row, col = chosen_frontier
        resolution = self.map_data.info.resolution
        origin = self.map_data.info.origin
        # ci sarebbe anche w ma non mi interessa, è sempre uguale a 1 perché non parliamo di orientamento
        x = col * resolution + origin.position.x
        y = row * resolution + origin.position.y

        self.get_logger().info(f'Selected frontier at grid ({row}, {col}) -> world ({x:.2f}, {y:.2f})')
        self.navigate_to(x, y)


def main(args=None):
    rclpy.init(args=args)
    explorer = ExplorerNode()
    try:
        rclpy.spin(explorer) #mantiene il nodo attvo e in ascolto
    except KeyboardInterrupt:
        explorer.get_logger().info('Explorer interrupted by user')
    finally:
        explorer.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()