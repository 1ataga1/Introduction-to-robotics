#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from enum import Enum
import math

# Importiamo i messaggi e i servizi necessari
from geometry_msgs.msg import Twist       
from nav_msgs.msg import Odometry         
from std_msgs.msg import Bool        
from sensor_msgs.msg import LaserScan
from irob_interfaces.srv import Activate, Deactivate, GetGoal, AtGoal


class MissionStates(Enum):
    INIT = 0
    ACTIVATING = 1
    GETTING_GOAL = 2
    GOING_TO_GOAL = 3
    CHECKING_AT_GOAL = 4
    DEACTIVATING = 5
    MISSION_COMPLETE = 6

class SMStudentsNode(Node):
    def __init__(self):
        super().__init__('sm_students_node')

        # --- Variabili di stato ---
        self.current_state = MissionStates.INIT
        self.robot_pose = None
        self.current_goal = None
        self.previous_goal = (0.0, 0.0)
        self.is_robot_active = False
        self.future = None
        
        # Parametri di sicurezza per TurtleBot
        self.max_linear_speed = 0.08  
        self.max_angular_speed = 0.4   
        self.position_tolerance = 0.05
        
        # Timeout per rilevare goal irraggiungibili
        self.navigation_start_time = None
        self.max_navigation_time = 100.0  # Secondi massimi per raggiungere un goal
        self.stuck_threshold = 0.05  # Movimento minimo per non essere considerato bloccato
        self.last_position = None
        self.stuck_check_time = None

        # --- Setup della servizi e topic ---
        self.activate_client = self.create_client(Activate, 'activate')
        self.deactivate_client = self.create_client(Deactivate, 'deactivate')
        self.get_goal_client = self.create_client(GetGoal, 'get_goal')
        self.at_goal_client = self.create_client(AtGoal, 'at_goal')

        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.robot_state_sub = self.create_subscription(Bool, '/robot_active', self.robot_state_callback, 10)

        self.timer = self.create_timer(0.1, self.state_machine_callback)
        self.get_logger().info("Nodo pronto con navigazione migliorata.")

    def robot_state_callback(self, msg):
        self.is_robot_active = msg.data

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
        
        # Controlla ogni 5 secondi
        time_diff = (current_time - self.stuck_check_time).nanoseconds / 1e9
        if time_diff < 5.0:
            return False
        
        # Calcola quanto si è mosso
        dx = self.robot_pose[0] - self.last_position[0]
        dy = self.robot_pose[1] - self.last_position[1]
        distance_moved = math.sqrt(dx*dx + dy*dy)
        
        # Aggiorna per il prossimo check
        self.last_position = (self.robot_pose[0], self.robot_pose[1])
        self.stuck_check_time = current_time
        
        # Se si è mosso meno di 5cm in 5 secondi, è bloccato
        if distance_moved < self.stuck_threshold:
            self.get_logger().warn(f"Robot bloccato! Movimento: {distance_moved:.3f}m in 5s")
            return True
        
        return False
        
    def stop_robot(self):
        stop_command = Twist()
        self.cmd_vel_pub.publish(stop_command)

    def calculate_safe_navigation_command(self, distance_to_goal, angle_error):
        command = Twist()
        
        # Normalizza l'errore angolare
        while angle_error > math.pi:
            angle_error -= 2 * math.pi
        while angle_error < -math.pi:
            angle_error += 2 * math.pi
        
        # Controllo angolare proporzionale con limiti di sicurezza
        angular_gain = 0.8
        command.angular.z = max(min(angular_gain * angle_error, self.max_angular_speed), -self.max_angular_speed)
        
        # Controllo lineare: muoviti avanti solo se ben orientato
        if abs(angle_error) < 0.5:  # Circa 30 gradi
            # Velocità proporzionale alla distanza ma limitata
            linear_gain = 0.3
            desired_speed = linear_gain * distance_to_goal
            command.linear.x = max(min(desired_speed, self.max_linear_speed), 0.02)
        else:
            # Se non orientato bene, muoviti molto lentamente mentre ruoti
            command.linear.x = 0.01
        
        return command

    def state_machine_callback(self):
        
        # Gestione delle risposte dei servizi
        if self.future:
            if self.future.done():
                try:
                    response = self.future.result()
                    
                    if self.current_state == MissionStates.ACTIVATING:
                        self.get_logger().info("Robot attivato con successo")
                        self.current_state = MissionStates.GETTING_GOAL
                   
                    elif self.current_state == MissionStates.GETTING_GOAL:
                        self.previous_goal = self.current_goal
                        self.current_goal = (response.goal_x, response.goal_y)
                        self.get_logger().info(f"Nuovo goal ricevuto: {self.current_goal}")
                        
                        if self.current_goal == self.previous_goal:
                            self.get_logger().info("Missione completata - goal identico al precedente")
                            self.current_state = MissionStates.DEACTIVATING
                        else:
                            # Reset dei timer quando inizia una nuova navigazione
                            self.navigation_start_time = self.get_clock().now()
                            self.last_position = None
                            self.stuck_check_time = None
                            self.current_state = MissionStates.GOING_TO_GOAL
                   
                    elif self.current_state == MissionStates.CHECKING_AT_GOAL:
                        if response.success:
                            self.get_logger().info("Goal raggiunto con successo!")
                            # Reset timer prima di richiedere nuovo goal
                            self.navigation_start_time = None
                            self.last_position = None
                            self.stuck_check_time = None
                            self.current_state = MissionStates.GETTING_GOAL
                        else:
                            # Goal non raggiunto - potrebbe essere irraggiungibile
                            self.get_logger().warn("Goal non raggiunto - richiedo nuovo goal")
                            # Reset timer prima di richiedere nuovo goal
                            self.navigation_start_time = None
                            self.last_position = None
                            self.stuck_check_time = None
                            self.current_state = MissionStates.GETTING_GOAL
                   
                    elif self.current_state == MissionStates.DEACTIVATING:
                        self.get_logger().info("Robot disattivato con successo")
                        self.current_state = MissionStates.MISSION_COMPLETE

                except Exception as e:
                    self.get_logger().error(f"Errore nella risposta del servizio: {e}")
               
                self.future = None
            return

        # Esecuzione degli stati
        if self.current_state == MissionStates.INIT:
            self.get_logger().info("Inizializzazione missione...")
            self.current_state = MissionStates.ACTIVATING

        elif self.current_state == MissionStates.ACTIVATING:
            self.get_logger().info("Attivazione robot in corso...")
            if self.activate_client.wait_for_service(timeout_sec=1.0):
                self.future = self.activate_client.call_async(Activate.Request())
            else:
                self.get_logger().warn("Servizio activate non disponibile")

        elif self.current_state == MissionStates.GETTING_GOAL:
            self.get_logger().info("Richiesta nuovo goal...")
            if self.get_goal_client.wait_for_service(timeout_sec=1.0):
                self.future = self.get_goal_client.call_async(GetGoal.Request())
            else:
                self.get_logger().warn("Servizio get_goal non disponibile")

        elif self.current_state == MissionStates.GOING_TO_GOAL:
            # Controlli di sicurezza
            if not self.is_robot_active:
                self.get_logger().warn("Robot non attivo - fermo")
                self.stop_robot()
                return
            
            if self.robot_pose is None or self.current_goal is None:
                self.get_logger().warn("Dati mancanti per navigazione")
                return

            # Calcola distanza al goal
            dx = self.current_goal[0] - self.robot_pose[0]
            dy = self.current_goal[1] - self.robot_pose[1]
            distance = math.sqrt(dx*dx + dy*dy)

            # Controlla timeout - se passa troppo tempo, il goal potrebbe essere irraggiungibile
            current_time = self.get_clock().now()
            elapsed_time = (current_time - self.navigation_start_time).nanoseconds / 1e9
            
            if elapsed_time > self.max_navigation_time:
                self.get_logger().warn(f"Timeout navigazione ({elapsed_time:.1f}s) - goal probabilmente irraggiungibile")
                self.stop_robot()
                self.current_state = MissionStates.CHECKING_AT_GOAL
                return
            
            # Controlla se il robot è bloccato
            if self.is_robot_stuck():
                self.get_logger().warn("Robot bloccato - goal probabilmente irraggiungibile")
                self.stop_robot()
                self.current_state = MissionStates.CHECKING_AT_GOAL
                return

            # Controlla se siamo arrivati
            if distance < self.position_tolerance:
                self.get_logger().info(f"Vicino al goal (dist: {distance:.3f}m) - verifico arrivo")
                self.stop_robot()
                self.current_state = MissionStates.CHECKING_AT_GOAL
                return

            angle_to_goal = math.atan2(dy, dx)
            angle_error = angle_to_goal - self.robot_pose[2]
                
            command = self.calculate_safe_navigation_command(distance, angle_error)
            self.cmd_vel_pub.publish(command)

        elif self.current_state == MissionStates.CHECKING_AT_GOAL:
            self.get_logger().info("Verifica arrivo al goal...")
            if self.at_goal_client.wait_for_service(timeout_sec=1.0):
                self.future = self.at_goal_client.call_async(AtGoal.Request())
            else:
                self.get_logger().warn("Servizio at_goal non disponibile")

        elif self.current_state == MissionStates.DEACTIVATING:
            self.get_logger().info("Disattivazione robot...")
            self.stop_robot()
            if self.deactivate_client.wait_for_service(timeout_sec=1.0):
                self.future = self.deactivate_client.call_async(Deactivate.Request())
            else:
                self.get_logger().warn("Servizio deactivate non disponibile")

        elif self.current_state == MissionStates.MISSION_COMPLETE:
            self.get_logger().info("MISSIONE COMPLETATA CON SUCCESSO!")
            self.stop_robot()
            self.timer.cancel()
            return

def main(args=None):
    rclpy.init(args=args)
    
    try:
        sm_node = SMStudentsNode()
        rclpy.spin(sm_node)
    except KeyboardInterrupt:
        print("\nInterruzione da tastiera ricevuta")
    finally:
        if 'sm_node' in locals():
            sm_node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()