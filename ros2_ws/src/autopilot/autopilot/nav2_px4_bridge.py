#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from px4_msgs.msg import OffboardControlMode, TrajectorySetpoint, VehicleCommand, VehicleOdometry
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy, qos_profile_sensor_data
import math

class UnifiedNav2PX4Bridge(Node):
    def __init__(self):
        super().__init__('nav2_px4_bridge')
        
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )
        
        self.offboard_pub = self.create_publisher(OffboardControlMode, '/fmu/in/offboard_control_mode', qos_profile)
        self.traj_pub = self.create_publisher(TrajectorySetpoint, '/fmu/in/trajectory_setpoint', qos_profile)
        self.veh_cmd_pub = self.create_publisher(VehicleCommand, '/fmu/in/vehicle_command', qos_profile)
        
        self.odom_sub = self.create_subscription(VehicleOdometry, '/fmu/out/vehicle_odometry', self.odom_callback, qos_profile_sensor_data)
        self.cmd_vel_sub = self.create_subscription(Twist, '/cmd_vel', self.cmd_vel_callback, 10)
        
        self.current_yaw = 0.0
        self.vx_ned = 0.0
        self.vy_ned = 0.0
        self.yaw_rate = 0.0
        
        self.counter = 0
        self.state = "TAKEOFF"
        
        self.timer = self.create_timer(0.05, self.timer_callback)
        self.get_logger().info("🚀 Pont Unifié: Initialisation du Décollage...")

    def odom_callback(self, msg):
        q = msg.q
        self.current_yaw = math.atan2(2.0 * (q[0] * q[3] + q[1] * q[2]), 1.0 - 2.0 * (q[2] * q[2] + q[3] * q[3]))

    def cmd_vel_callback(self, msg):
        vx_body = msg.linear.x
        vy_body = -msg.linear.y 
        
        self.vx_ned = vx_body * math.cos(self.current_yaw) - vy_body * math.sin(self.current_yaw)
        self.vy_ned = vx_body * math.sin(self.current_yaw) + vy_body * math.cos(self.current_yaw)
        
        self.yaw_rate = -msg.angular.z

    def publish_vehicle_command(self, command, param1=0.0, param2=0.0):
        msg = VehicleCommand()
        msg.param1 = float(param1)
        msg.param2 = float(param2)
        msg.command = command
        msg.target_system = 1
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.veh_cmd_pub.publish(msg)

    def timer_callback(self):
        self.counter += 1
        
        offboard_msg = OffboardControlMode()
        offboard_msg.acceleration = False
        offboard_msg.attitude = False
        offboard_msg.body_rate = False
        offboard_msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        
        traj_msg = TrajectorySetpoint()
        traj_msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        
        # OBLIGATOIRE : On désactive les accélérations pour ne pas bloquer PX4
        traj_msg.acceleration = [float('nan'), float('nan'), float('nan')]
        traj_msg.jerk = [float('nan'), float('nan'), float('nan')]

        if self.state == "TAKEOFF":
            # Le drone maintient sa position X/Y actuelle, et monte droit à 5 mètres
            offboard_msg.position = True
            offboard_msg.velocity = True
            
            traj_msg.position = [float('nan'), float('nan'), -5.0]
            traj_msg.velocity = [0.0, 0.0, float('nan')]
            traj_msg.yaw = float('nan')
            traj_msg.yawspeed = 0.0
            
            if self.counter == 20: # Décollage après 1 seconde
                self.publish_vehicle_command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)
                self.publish_vehicle_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)
                self.get_logger().info("🛫 Ordre de décollage immédiat envoyé !")
            
            if self.counter > 200: # 10 secondes
                self.state = "NAV2"
                self.get_logger().info("🤖 Mode Nav2 Activé ! En attente d'ordres RViz...")
        
        elif self.state == "NAV2":
            # On coupe le contrôleur de position pour débloquer la rotation !
            offboard_msg.position = False
            offboard_msg.velocity = True
            
            traj_msg.position = [float('nan'), float('nan'), float('nan')]
            traj_msg.velocity = [self.vx_ned, self.vy_ned, 0.0] # Z=0.0 pour maintenir l'altitude
            traj_msg.yaw = float('nan')
            traj_msg.yawspeed = self.yaw_rate

        self.offboard_pub.publish(offboard_msg)
        self.traj_pub.publish(traj_msg)

def main(args=None):
    rclpy.init(args=args)
    node = UnifiedNav2PX4Bridge()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()