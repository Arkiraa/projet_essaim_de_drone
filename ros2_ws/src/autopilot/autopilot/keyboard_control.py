#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from px4_msgs.msg import OffboardControlMode, TrajectorySetpoint, VehicleCommand

import sys
import select
import termios
import tty

# --- Raccourcis Clavier (Clavier AZERTY) ---
# Z/S : Avancer/Reculer
# Q/D : Gauche/Droite
# A/E : Rotation sur soi même 
# Flèches Haut/Bas : Monter/Descendre
# Espace : Freinage d'urgence (Hover)
# T : Décoller (Armer + Mode Offboard)
# P : Mode Automatique (Va à un point précis)
# M : Mode Manuel (Clavier)

msg = """
🕹️  PANNEAU DE CONTRÔLE DU DRONE 🕹️
-----------------------------------
T : ARM & DECOLLAGE (5m)
Espace : ARRET D'URGENCE (Vol stationnaire)

M : Mode MANUEL (Clavier)
P : Mode AUTO (Va au point X=10, Y=10)

Contrôle Manuel (Mode M) :
 A Z E       Flèche Haut (Monter)
 Q S D      Flèche Bas  (Descendre)
  
"""

class KeyboardControlNode(Node):
    def __init__(self):
        super().__init__('keyboard_control_node')

        # Configuration QoS pour communiquer avec PX4
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )

        # Publishers vers PX4
        self.offboard_control_mode_publisher = self.create_publisher(OffboardControlMode, '/fmu/in/offboard_control_mode', qos_profile)
        self.trajectory_setpoint_publisher = self.create_publisher(TrajectorySetpoint, '/fmu/in/trajectory_setpoint', qos_profile)
        self.vehicle_command_publisher = self.create_publisher(VehicleCommand, '/fmu/in/vehicle_command', qos_profile)

        # Variables d'état
        self.mode = 'MANUAL'  # MANUAL ou AUTO
        self.armed = False
        
        # Vitesses cibles (Manuel)
        self.target_vx = 0.0
        self.target_vy = 0.0
        self.target_vz = 0.0
        self.target_yaw_rate = 0.0
        
        # Position cible (Auto)
        self.target_x = 10.0
        self.target_y = 10.0
        self.target_z = -5.0 # Attention: dans PX4 l'axe Z est inversé (NED). -5 = 5m de haut.

        # Configuration du terminal pour lire les touches en direct
        self.settings = termios.tcgetattr(sys.stdin)

        # Timer à 50Hz (Obligatoire pour maintenir le mode Offboard de PX4)
        self.timer = self.create_timer(0.02, self.timer_callback)
        print(msg)

    def get_key(self):
        """Lit la touche pressée sans bloquer le terminal"""
        tty.setraw(sys.stdin.fileno())
        rlist, _, _ = select.select([sys.stdin], [], [], 0.01)
        if rlist:
            key = sys.stdin.read(1)
            # Gestion des flèches directionnelles (qui génèrent 3 caractères)
            if key == '\x1b':
                key = sys.stdin.read(2)
        else:
            key = ''
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.settings)
        return key

    def publish_vehicle_command(self, command, param1=0.0, param2=0.0):
        """Envoie des commandes système à PX4 (Armer, Changer de mode)"""
        msg = VehicleCommand()
        msg.command = command
        msg.param1 = param1
        msg.param2 = param2
        msg.target_system = 1
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.vehicle_command_publisher.publish(msg)

    def timer_callback(self):
        # 1. Lire le clavier
        key = self.get_key()
        
        if key == 't' or key == 'T':
            self.get_logger().info("Décollage")
            # Armer le drone
            self.publish_vehicle_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)
            # Passer en mode Offboard
            self.publish_vehicle_command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)
            self.target_vz = -2.0 # Vitesse vers le haut
            
        elif key == 'm' or key == 'M':
            self.mode = 'MANUAL'
            self.get_logger().info("Mode MANUEL activé")
            
        elif key == 'p' or key == 'P':
            self.mode = 'AUTO'
            self.get_logger().info(f"Mode AUTO : En route vers X={self.target_x}, Y={self.target_y}")

        elif key == ' ':
            self.get_logger().info("FREINAGE D'URGENCE !")
            self.target_vx = 0.0
            self.target_vy = 0.0
            self.target_vz = 0.0
            self.target_yaw_rate = 0.0
            
        # Contrôles de mouvement (AZERTY) - Uniquement en manuel
        if self.mode == 'MANUAL':
            if key == 'z' or key == 'Z': self.target_vx = 2.0   # Avancer (Axe X)
            elif key == 's' or key == 'S': self.target_vx = -2.0  # Reculer
            elif key == 'q' or key == 'Q': self.target_vy = -2.0  # Gauche (Axe Y)
            elif key == 'd' or key == 'D': self.target_vy = 2.0   # Droite
            elif key == '[A': self.target_vz = -2.0 # Flèche Haut (Monter)
            elif key == '[B': self.target_vz = 2.0  # Flèche Bas (Descendre)
            elif key == 'a' or key == 'A' : self.target_yaw_rate = -1.0 
            elif key == 'e' or key == 'E' : self.target_yaw_rate = 1.0
            elif key == '': # Si aucune touche n'est pressée, on ralentit doucement
                self.target_vx *= 0.8
                self.target_vy *= 0.8
                self.target_vz *= 0.8
                self.target_yaw_rate *= 0.8

        # 2. Dire à PX4 quel type de contrôle on utilise (Vitesse ou Position)
        offboard_msg = OffboardControlMode()
        offboard_msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        if self.mode == 'MANUAL':
            offboard_msg.position = False
            offboard_msg.velocity = True
        else:
            offboard_msg.position = True
            offboard_msg.velocity = False
        
        offboard_msg.acceleration = False
        offboard_msg.attitude = False
        offboard_msg.body_rate = False
        self.offboard_control_mode_publisher.publish(offboard_msg)

        # 3. Envoyer le Setpoint (Vitesse ou Position)
        trajectory_msg = TrajectorySetpoint()
        trajectory_msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        
        if self.mode == 'MANUAL':
            trajectory_msg.position = [float('nan'), float('nan'), float('nan')] # On ignore la position
            trajectory_msg.velocity = [self.target_vx, self.target_vy, self.target_vz]
            trajectory_msg.yaw = float('nan')
            trajectory_msg.yawspeed = self.target_yaw_rate
        else:
            # Mode AUTO
            trajectory_msg.position = [self.target_x, self.target_y, self.target_z]
            trajectory_msg.velocity = [float('nan'), float('nan'), float('nan')]
            trajectory_msg.yaw = 0.0 # Regarder vers le Nord
            trajectory_msg.yawspeed = float('nan')
            
        self.trajectory_setpoint_publisher.publish(trajectory_msg)

def main(args=None):
    rclpy.init(args=args)
    node = KeyboardControlNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Remettre le terminal à la normale en quittant
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, node.settings)
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()