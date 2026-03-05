#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy

# Import des messages PX4
from px4_msgs.msg import OffboardControlMode, TrajectorySetpoint, VehicleCommand, VehicleStatus

class TakeoffControl(Node):

    def __init__(self):
        super().__init__('takeoff_control')

        # Configuration QoS (Qualité de Service) indispensable pour parler au drone
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )

        # Publishers
        self.offboard_control_mode_publisher_ = self.create_publisher(
            OffboardControlMode, '/fmu/in/offboard_control_mode', qos_profile)
        self.trajectory_setpoint_publisher_ = self.create_publisher(
            TrajectorySetpoint, '/fmu/in/trajectory_setpoint', qos_profile)
        self.vehicle_command_publisher_ = self.create_publisher(
            VehicleCommand, '/fmu/in/vehicle_command', qos_profile)
        self.vehicle_status_subscriber_ = self.create_subscription(
            VehicleStatus, '/fmu/out/vehicle_status', self.vehicle_status_callback, qos_profile)

        # Variables
        self.vehicle_nav_state = VehicleStatus.NAVIGATION_STATE_MAX
        self.counter = 0

        # Timer (10Hz -> 10 fois par seconde)
        self.timer = self.create_timer(0.1, self.timer_callback)
        print("--- PRÊT POUR LE DÉCOLLAGE ---")

    def vehicle_status_callback(self, msg):
        self.vehicle_nav_state = msg.nav_state

    def publish_vehicle_command(self, command, param1=0.0, param2=0.0):
        msg = VehicleCommand()
        msg.param1 = param1
        msg.param2 = param2
        msg.command = command
        msg.target_system = 1
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.vehicle_command_publisher_.publish(msg)

    def timer_callback(self):
        # 1. Heartbeat (Battement de coeur) : Dire au drone qu'on contrôle la POSITION
        msg_mode = OffboardControlMode()
        msg_mode.position = True
        msg_mode.velocity = False
        msg_mode.acceleration = False
        msg_mode.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.offboard_control_mode_publisher_.publish(msg_mode)

        # 2. Consigne de position (Aller à 5m de haut)
        # NED : North, East, Down. Donc -5.0 = 5m vers le ciel.
        msg_traj = TrajectorySetpoint()
        msg_traj.position = [0.0, 0.0 , -5.0]
        msg_traj.yaw = -3.14 # Face au sud

        msg_traj.velocity = [float('nan'), float('nan'), float('nan')]
        msg_traj.acceleration = [float('nan'), float('nan'), float('nan')]
        msg_traj.jerk = [float('nan'), float('nan'), float('nan')]

        msg_traj.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.trajectory_setpoint_publisher_.publish(msg_traj)

        # 3. Séquence d'armement (Après 1 seconde d'envoi de consigne)
        if self.counter == 10:
            # Passer en mode Offboard
            self.publish_vehicle_command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)
            # Armer
            self.publish_vehicle_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)
            print(">>> ORDRE DE DÉCOLLAGE ENVOYÉ <<<")

        if self.counter < 100:
            self.counter += 1

def main(args=None):
    rclpy.init(args=args)
    node = TakeoffControl()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
