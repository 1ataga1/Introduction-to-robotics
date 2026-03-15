#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from enum import Enum
import math
from geometry_msgs.msg import Twist       
from nav_msgs.msg import Odometry         
from std_msgs.msg import Bool             
from sensor_msgs.msg import LaserScan    
from irob_interfaces.srv import Activate, Deactivate, GetGoal, AtGoal

# BEHAVIOR TREE NODE STATUSES
#ogni bt puo restituire questi valori 
class NodeStatus(Enum):
    SUCCESS = 0
    FAILURE = 1
    RUNNING = 2

# BASE BEHAVIOR TREE NODE - tutti ereditano da questa
class BTNode:
    def __init__(self, name):
        self.name = name
        self.status = NodeStatus.FAILURE
    
    def tick(self): #ritorna lo stato sopra
        raise NotImplementedError


# COMPOSITE NODES- nodi di condizione azione quelli senza figli sono foglie gli altri rami
class SequenceNode(BTNode):
    def __init__(self, name, children):
        super().__init__(name)
        self.children = children
        self.current_child = 0
    
    def tick(self):
        while self.current_child < len(self.children):
            child_status = self.children[self.current_child].tick()
            
            if child_status == NodeStatus.RUNNING:
                self.status = NodeStatus.RUNNING
                return self.status
            elif child_status == NodeStatus.FAILURE:
                self.current_child = 0
                self.status = NodeStatus.FAILURE
                return self.status
            else:  # SUCCESS
                self.current_child += 1
        
        self.current_child = 0
        self.status = NodeStatus.SUCCESS
        return self.status


class FallbackNode(BTNode):
    def __init__(self, name, children):
        super().__init__(name)
        self.children = children
        self.current_child = 0
    
    def tick(self):
        while self.current_child < len(self.children):
            child_status = self.children[self.current_child].tick()
            
            if child_status == NodeStatus.RUNNING:
                self.status = NodeStatus.RUNNING
                return self.status
            elif child_status == NodeStatus.SUCCESS:
                self.current_child = 0
                self.status = NodeStatus.SUCCESS
                return self.status
            else:  # FAILURE
                self.current_child += 1
        
        self.current_child = 0
        self.status = NodeStatus.FAILURE
        return self.status


# DECISION TREE CONDITION NODES 
class CheckRobotDeactivated(BTNode):
    def __init__(self, robot_node):
        super().__init__("CheckRobotDeactivated")
        self.robot_node = robot_node
    
    def tick(self):
        # Ci preoccupiamo della disattivazione solo DOPO che la missione è iniziata.
        if not self.robot_node.is_robot_active and self.robot_node.current_state != MissionStates.INIT:
            self.robot_node.get_logger().warn("Rilevata disattivazione esterna durante la missione!")
            self.status = NodeStatus.SUCCESS
        else:
            self.status = NodeStatus.FAILURE
        return self.status


class CheckNewGoalRequested(BTNode):
    def __init__(self, robot_node):
        super().__init__("CheckNewGoalRequested")
        self.robot_node = robot_node
    
    def tick(self):
        # Evita di considerare nuovi goal durante l'attivazione o riattivazione
        if self.robot_node.current_state in [MissionStates.ACTIVATING, MissionStates.INIT]:
            self.status = NodeStatus.FAILURE
            return self.status

        if self.robot_node.external_goal_request:
            self.robot_node.get_logger().info("New goal request detected by BT")
            self.status = NodeStatus.SUCCESS
        else:
            self.status = NodeStatus.FAILURE
        return self.status


#potrebbe essere utile se avessi una handle ma dato che non ce l'ho e assolutamente inutile
class CheckObstaclePresent(BTNode):
    def __init__(self, robot_node):
        super().__init__("CheckObstaclePresent")
        self.robot_node = robot_node
    
    def tick(self):
        if self.robot_node.obstacle_detected or self.robot_node.obstacle_avoidance_active:
            self.status = NodeStatus.SUCCESS
        else:
            self.status = NodeStatus.FAILURE
        return self.status
    
#avra priorita maggiore rispetto a request new goal quindi prima controllo e poi faccio new goal     
class CheckReactivation(BTNode):
    def __init__(self, robot_node):
        super().__init__("CheckReactivation")
        self.robot_node = robot_node
    
    def tick(self):
        # Se il robot è appena stato riattivato e aveva un goal salvato
        if self.robot_node.is_robot_active and self.robot_node.current_state == MissionStates.INIT and self.robot_node.current_goal is not None:
            self.robot_node.get_logger().info("Robot reactivated - ready to resume previous goal")
            self.status = NodeStatus.SUCCESS
        else:
            self.status = NodeStatus.FAILURE
        return self.status



# DECISION TREE ACTION NODES
class HandleDeactivation(BTNode):
    def __init__(self, robot_node):
        super().__init__("HandleDeactivation")
        self.robot_node = robot_node
    
    def tick(self):
        self.robot_node.get_logger().warn("Handling deactivation - stopping robot")
        self.robot_node.stop_robot()
        if self.current_goal is not None:
            self.saved_goal_before_deactivation = self.current_goal
        # Force state machine to go to INIT and wait for reactivation
        self.robot_node.current_state = MissionStates.INIT
        self.status = NodeStatus.SUCCESS
        return self.status

class HandleReactivation(BTNode):
    def __init__(self, robot_node):
        super().__init__("HandleReactivation")
        self.robot_node = robot_node

    def tick(self):
        self.robot_node.get_logger().info("Resuming navigation after reactivation")
        self.robot_node.current_state = MissionStates.GOING_TO_GOAL
        self.status = NodeStatus.SUCCESS
        return self.status


class HandleNewGoal(BTNode):
    def __init__(self, robot_node):
        super().__init__("HandleNewGoal")
        self.robot_node = robot_node
    
    def tick(self):
        self.robot_node.get_logger().info("Handling new goal request - interrupting current navigation")
        self.robot_node.stop_robot()
        # Force state machine to get new goal
        self.robot_node.current_state = MissionStates.GETTING_GOAL
        self.robot_node.external_goal_request = False
        self.status = NodeStatus.SUCCESS
        return self.status


class ExecuteStateMachine(BTNode):
    def __init__(self, robot_node):
        super().__init__("ExecuteStateMachine")
        self.robot_node = robot_node
    
    def tick(self):
        # Let the state machine execute one step
        self.robot_node.execute_state_machine()
        
        # Check if mission is complete
        if self.robot_node.current_state == MissionStates.MISSION_COMPLETE:
            self.status = NodeStatus.SUCCESS
        else:
            self.status = NodeStatus.RUNNING
        
        return self.status


# MISSION STATES (Original State Machine)
class MissionStates(Enum):
    INIT = 0
    ACTIVATING = 1
    GETTING_GOAL = 2
    GOING_TO_GOAL = 3
    CHECKING_AT_GOAL = 4
    DEACTIVATING = 5
    MISSION_COMPLETE = 6


# MAIN ROBOT NODE WITH BT + STATE MACHINE
class BTStudentsNode(Node):
    def __init__(self):
        super().__init__('BT_students_node')

        # --- Parametri di configurazione del robot ---
        self.max_linear_speed = 0.08          # Velocità lineare massima 
        self.max_angular_speed = 0.4          # Velocità angolare massima 
        self.position_tolerance = 0.05        # Distanza minima per considerare raggiunto il goal 
        self.obstacle_threshold = 0.2         # Soglia minima per rilevare un ostacolo 
        self.safe_threshold = 0.3             # Distanza minima per considerare il fronte libero 
        self.avoidance_timeout = 3.0          # Tempo massimo per evitare un ostacolo
        self.max_navigation_time = 60.0      # Tempo massimo per raggiungere un goal
        self.min_distance = 0.4
        self.stuck_threshold = 0.05           # Distanza minima percorsa per considerarsi "bloccato" 
        self.stuck_check_interval = 10.0      # Intervallo di tempo tra controlli di "blocco"
        self.angular_gain = 0.8               # Guadagno per la rotazione verso il goal
        self.linear_gain = 0.3                # Guadagno per la velocità lineare
        self.saved_goal_before_deactivation = None


        # --- State Machine ---
        self.current_state = MissionStates.INIT
        self.robot_pose = None
        self.current_goal = None
        self.previous_goal = (0.0, 0.0)
        self.is_robot_active = False  #il nodo deve partire inattivo 
        self.future = None
        
        
        # --- Sensor Integration ---
        self.obstacle_detected = False
        self.obstacle_avoidance_active = False
        self.avoidance_start_time = 0.0
        self.clear_path_found = False
        
        # --- External Interruption Flags ---
        self.external_goal_request = False
        
        # --- Navigation Timeout  ---
        self.navigation_start_time = None
        self.last_position = None
        self.stuck_check_time = None

        # --- Setup Services and Topics ---
        self.activate_client = self.create_client(Activate, 'activate')
        self.deactivate_client = self.create_client(Deactivate, 'deactivate')
        self.get_goal_client = self.create_client(GetGoal, 'get_goal')
        self.activate_srv = self.create_service(Activate, 'activate', self.handle_activate_robot)
        self.deactivate_srv = self.create_service(Deactivate, 'deactivate', self.handle_deactivate_robot)
        self.at_goal_client = self.create_client(AtGoal, 'at_goal')
        
        self.get_goal_srv = self.create_service(GetGoal, 'get_goal_external', self.handle_external_goal_request)

        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.robot_state_sub = self.create_subscription(Bool, '/robot_active', self.robot_state_callback, 10)
        self.laser_sub = self.create_subscription(LaserScan, '/scan', self.laser_callback, 10)

        # --- BUILD BEHAVIOR TREE ---
        self.root = self.build_behavior_tree()
        
        self.timer = self.create_timer(0.1, self.bt_tick)

#costruzione del behaviour tree  in ordine di priorita dal maggiore al minore
    def build_behavior_tree(self):
        root = FallbackNode("Root_Priority_Selector", [
            
            #reactivation
            SequenceNode("Handle_Reactivation_Sequence", [
            CheckReactivation(self),
            HandleReactivation(self)
            ]),

            # Gestione goal esterni
            SequenceNode("Handle_NewGoal_Sequence", [
                CheckNewGoalRequested(self),
                HandleNewGoal(self)
            ]),

            # Gestione deattivazione robot
            SequenceNode("Handle_Deactivation_Sequence", [
                CheckRobotDeactivated(self),
                HandleDeactivation(self)
            ]),

            # Stato macchina normale
            ExecuteStateMachine(self)
            ])
        return root


    def bt_tick(self): #esegue il nodo, se il principale ritorna success si ferma il robot
        status = self.root.tick()
        
        if status == NodeStatus.SUCCESS:
            self.get_logger().info("MISSION COMPLETED SUCCESSFULLY!")
            self.stop_robot()
            self.timer.cancel()

    def execute_state_machine(self):
        # Handle service responses
        if self.future and self.future.done():
            try:
                response = self.future.result()

                if self.current_state == MissionStates.ACTIVATING:
                    self.get_logger().info("Robot activated successfully")
                    self.current_state = MissionStates.GETTING_GOAL
                    self.waiting_for_activation = False

                elif self.current_state == MissionStates.GETTING_GOAL:
                    self.previous_goal = self.current_goal
                    self.current_goal = (response.goal_x, response.goal_y)
                    
                    if self.external_goal_request:
                        self.get_logger().info(f"NEW EXTERNAL GOAL: ({response.goal_x:.2f}, {response.goal_y:.2f})")
                        self.external_goal_request = False
                    else:
                        self.get_logger().info(f"New goal: ({response.goal_x:.2f}, {response.goal_y:.2f})")

                    if self.current_goal == self.previous_goal:
                        self.get_logger().info("Mission complete - same goal received")
                        self.current_state = MissionStates.DEACTIVATING
                    else:
                        self.navigation_start_time = self.get_clock().now()
                        self.last_position = None
                        self.stuck_check_time = None
                        self.current_state = MissionStates.GOING_TO_GOAL

                elif self.current_state == MissionStates.CHECKING_AT_GOAL:
                    if response.success:
                        self.get_logger().info("Goal reached successfully!")
                        self.navigation_start_time = None
                        self.last_position = None
                        self.stuck_check_time = None
                        self.current_state = MissionStates.GETTING_GOAL
                    else:
                        self.get_logger().warn("Goal not reached - requesting new goal")
                        self.navigation_start_time = None
                        self.last_position = None
                        self.stuck_check_time = None
                        self.current_state = MissionStates.GETTING_GOAL

                elif self.current_state == MissionStates.DEACTIVATING:
                    self.get_logger().info("Robot deactivated successfully")
                    self.current_state = MissionStates.MISSION_COMPLETE

            except Exception as e:
                self.get_logger().error(f"Service error: {e}")

            self.future = None
            return

        # Execute state machine states
        if self.current_state == MissionStates.INIT:
            self.get_logger().info("Initializing mission...")
            self.current_state = MissionStates.ACTIVATING

        elif self.current_state == MissionStates.ACTIVATING:
            if not (self.future and not self.future.done()):
                self.get_logger().info("Activating robot...")
                if self.activate_client.wait_for_service(timeout_sec=1.0):
                    self.future = self.activate_client.call_async(Activate.Request())
                else:
                    self.get_logger().warn("Activate service not available")

        elif self.current_state == MissionStates.GETTING_GOAL:
            if not (self.future and not self.future.done()):
                self.get_logger().info("Requesting new goal...")
                if self.get_goal_client.wait_for_service(timeout_sec=1.0):
                    self.future = self.get_goal_client.call_async(GetGoal.Request())
                else:
                    self.get_logger().warn("Get_goal service not available")

        elif self.current_state == MissionStates.GOING_TO_GOAL:
            if not self.is_robot_active:
                self.get_logger().warn("Robot not active - stopping")
                self.stop_robot()
                return
            
            if self.robot_pose is None or self.current_goal is None:
                self.get_logger().warn("Missing data for navigation")
                return

            dx = self.current_goal[0] - self.robot_pose[0]
            dy = self.current_goal[1] - self.robot_pose[1]
            distance = math.sqrt(dx*dx + dy*dy)

            if self.navigation_start_time is None:
                self.navigation_start_time = self.get_clock().now()


            # Check timeout
            current_time = self.get_clock().now()
            elapsed_time = (current_time - self.navigation_start_time).nanoseconds / 1e9
            if elapsed_time > self.max_navigation_time and distance < self.min_distance:
                self.get_logger().warn(f"Navigation timeout ({elapsed_time:.1f}s)")
                self.stop_robot()
                self.current_state = MissionStates.CHECKING_AT_GOAL
                return
            
            # Check if stuck
            if self.is_robot_stuck():
                self.get_logger().warn("Robot stuck - goal unreachable")
                self.stop_robot()
                self.current_state = MissionStates.CHECKING_AT_GOAL
                return

            # Check if at goal
            if distance < self.position_tolerance:
                self.get_logger().info(f"Near goal (dist: {distance:.3f}m)")
                self.stop_robot()
                self.current_state = MissionStates.CHECKING_AT_GOAL
                return

            angle_to_goal = math.atan2(dy, dx)
            angle_error = angle_to_goal - self.robot_pose[2]

            command = self.calculate_safe_navigation_command(distance, angle_error)
            self.cmd_vel_pub.publish(command)

        elif self.current_state == MissionStates.CHECKING_AT_GOAL:
            if not (self.future and not self.future.done()):
                self.get_logger().info("Checking goal arrival...")
                if self.at_goal_client.wait_for_service(timeout_sec=1.0):
                    self.future = self.at_goal_client.call_async(AtGoal.Request())
                else:
                    self.get_logger().warn("At_goal service not available")

        elif self.current_state == MissionStates.DEACTIVATING:
            if not (self.future and not self.future.done()):
                self.get_logger().info("Deactivating robot...")
                self.stop_robot()
                if self.deactivate_client.wait_for_service(timeout_sec=1.0):
                    self.future = self.deactivate_client.call_async(Deactivate.Request())
                else:
                    self.get_logger().warn("Deactivate service not available")

    # CALLBACK METHODS 
    def handle_external_goal_request(self, request, response):
        self.get_logger().info("RICHIESTA OBIETTIVO ESTERNA RICEVUTA!")
        
        # Interrompe immediatamente qualsiasi azione in corso
        self.stop_robot()
        self.future = None # Annulla eventuali attese di servizi
        self.external_goal_request = True

        # Forza la State Machine a richiedere un nuovo obiettivo
        self.current_state = MissionStates.GETTING_GOAL
        
        self.get_logger().info("   -> Interruzione azione corrente. Inizio richiesta nuovo obiettivo.")
        response.goal_x = 0.0
        response.goal_y = 0.0
        return response

    def laser_callback(self, msg):
        valid_ranges = [r for r in msg.ranges if not math.isinf(r) and not math.isnan(r)]

        if valid_ranges:
            front_ranges = []
            total_rays = len(msg.ranges)
            front_sector = int(total_rays * 0.17)  # ±30 degrees
            
            front_ranges.extend([r for r in msg.ranges[:front_sector] if not math.isinf(r) and not math.isnan(r)])
            front_ranges.extend([r for r in msg.ranges[-front_sector:] if not math.isinf(r) and not math.isnan(r)])
            
            front_min_distance = min(front_ranges) if front_ranges else float('inf')
            
            if front_min_distance < self.obstacle_threshold:
                if not self.obstacle_detected:
                    self.get_logger().warn(f"OBSTACLE at {front_min_distance:.2f}m - STOPPING!")
                    self.obstacle_avoidance_active = True
                    self.avoidance_start_time = self.get_clock().now().nanoseconds / 1e9
                self.obstacle_detected = True
                self.clear_path_found = False
                
            elif front_min_distance > self.safe_threshold and self.obstacle_avoidance_active:
                self.get_logger().info(f"Clear path found - distance: {front_min_distance:.2f}m")
                self.clear_path_found = True
                
            elif front_min_distance > self.safe_threshold:
                if self.obstacle_detected:
                    self.get_logger().info(f"Path clear - distance: {front_min_distance:.2f}m")
                self.obstacle_detected = False
                self.obstacle_avoidance_active = False
                self.clear_path_found = False

    def robot_state_callback(self, msg):
        prev_state = self.is_robot_active
        self.is_robot_active = msg.data
        
        if prev_state and not self.is_robot_active:
            self.get_logger().warn("ROBOT DEACTIVATED EXTERNALLY (detected by topic)!")
            self.stop_robot
            self.current_state = MissionStates.DEACTIVATING
            # BT will handle this in next tick

    def odom_callback(self, msg):
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.robot_pose = (x, y, yaw)

    def is_robot_stuck(self):
        if self.robot_pose is None:
            return False
        
        current_time = self.get_clock().now()
        
        if self.last_position is None:
            self.last_position = (self.robot_pose[0], self.robot_pose[1])
            self.stuck_check_time = current_time
            return False
        
        time_diff = (current_time - self.stuck_check_time).nanoseconds / 1e9
        if time_diff < self.stuck_check_interval:
            return False
        
        dx = self.robot_pose[0] - self.last_position[0]
        dy = self.robot_pose[1] - self.last_position[1]
        distance_moved = math.sqrt(dx*dx + dy*dy)
        
        self.last_position = (self.robot_pose[0], self.robot_pose[1])
        self.stuck_check_time = current_time
        
        if distance_moved < self.stuck_threshold:
            self.get_logger().warn(f"Robot stuck! Moved only {distance_moved:.3f}m in {self.stuck_check_interval}s")
            return True
        
        return False

    def stop_robot(self):
        stop_command = Twist()
        self.cmd_vel_pub.publish(stop_command)

    def calculate_safe_navigation_command(self, distance_to_goal, angle_error):
        command = Twist()
        current_time = self.get_clock().now().nanoseconds / 1e9

        # OBSTACLE AVOIDANCE STRATEGY (sensor-driven)
        if self.obstacle_detected or self.obstacle_avoidance_active:
            
            if current_time - self.avoidance_start_time > self.avoidance_timeout:
                self.get_logger().warn("Avoidance timeout - reversing")
                command.linear.x = -0.05
                command.angular.z = 0.0
                if current_time - self.avoidance_start_time > self.avoidance_timeout + 2.0:
                    self.obstacle_avoidance_active = False
                    self.avoidance_start_time = current_time
                return command
            
            if self.clear_path_found:
                self.get_logger().info("Attempting to move on clear path")
                command.linear.x = 0.03
                command.angular.z = 0.0
                self.obstacle_avoidance_active = False
                self.clear_path_found = False
                return command
            
            self.get_logger().warn("Rotating to avoid obstacle")
            command.linear.x = 0.0
            command.angular.z = 0.5
            return command

        # NORMAL NAVIGATION normalizzazione angolo
        while angle_error > math.pi:
            angle_error -= 2 * math.pi
        while angle_error < -math.pi:
            angle_error += 2 * math.pi
        
        # Angular control
        command.angular.z = max(min(self.angular_gain * angle_error, self.max_angular_speed), -self.max_angular_speed)
        
        # Linear control
        if abs(angle_error) < 0.5:
            desired_speed = self.linear_gain * distance_to_goal
            command.linear.x = max(min(desired_speed, self.max_linear_speed), 0.02)
        else:
            command.linear.x = 0.01
        
        return command
    
    def handle_activate_robot(self, request, response):
        if not self.is_robot_active:
            self.is_robot_active = True
            response.success = True
            response.message = "Robot activated successfully."
            self.get_logger().info("Robot ACTIVATED.")
            self.current_state = MissionStates.ACTIVATING
            if self.timer.is_canceled():
                self.timer.reset()
            if self.saved_goal_before_deactivation is not None:
                self.get_logger().info(f"Restoring previous goal after reactivation: {self.saved_goal_before_deactivation}")
                self.current_goal = self.saved_goal_before_deactivation
                self.saved_goal_before_deactivation = None
                # Salta la fase GETTING_GOAL, torna direttamente a GOING_TO_GOAL
                self.current_state = MissionStates.GOING_TO_GOAL
            else:
                self.current_state = MissionStates.ACTIVATING


        else:
            response.success = True
            response.message = "Robot is already active."
            self.get_logger().warn("Activation called, but robot is already active.")
        return response
    

    def handle_deactivate_robot(self, request, response):
        if self.is_robot_active:
            self.is_robot_active = False
            response.success = True
            response.message = "Robot deactivated successfully."
            self.get_logger().info("Robot DEACTIVATED.")
            self.stop_robot()
            self.current_state = MissionStates.DEACTIVATING
            if self.current_goal is not None:
                self.saved_goal_before_deactivation = self.current_goal
            
        else:
            response.success = True
            response.message = "Robot is already active."
            self.get_logger().warn("Activation called, but robot is already active.")
        return response


def main(args=None):
    rclpy.init(args=args)
    
    try:
        bt_node = BTStudentsNode()
        rclpy.spin(bt_node)
    except KeyboardInterrupt:
        print("\nKeyboard interrupt received")
    finally:
        if 'bt_node' in locals():
            bt_node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()