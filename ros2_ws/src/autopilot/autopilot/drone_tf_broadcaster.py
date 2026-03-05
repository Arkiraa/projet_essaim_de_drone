import rclpy
from rclpy.node import Node
from px4_msgs.msg import VehicleOdometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster
from rclpy.qos import qos_profile_sensor_data
import math 

class DroneTfBroadcaster(Node):
    def __init__(self):
        super().__init__('drone_tf_broadcaster')
        self.tf_broadcaster = TransformBroadcaster(self)
        self.static_tf_broadcaster = StaticTransformBroadcaster(self)

        # ✅ Publier une fois : base_link → link (position du LiDAR sur le drone)
        static_t = TransformStamped()
        static_t.header.stamp = self.get_clock().now().to_msg()
        static_t.header.frame_id = 'base_link'
        static_t.child_frame_id = 'link'          # ← le frame_id de ton LiDAR Gazebo
        static_t.transform.translation.x = 0.0   # ← ajuste si le lidar n'est pas au centre
        static_t.transform.translation.y = 0.0
        static_t.transform.translation.z = 0.0
        static_t.transform.rotation.w = 1.0
        self.static_tf_broadcaster.sendTransform(static_t)
        
        # On utilise le QoS "Sensor Data" (Best Effort) pour écouter PX4
        self.subscription = self.create_subscription(
            VehicleOdometry,
            '/fmu/out/vehicle_odometry',
            self.odom_callback,
            qos_profile_sensor_data)

    def odom_callback(self, msg):
        t = TransformStamped()
        
        t.header.stamp = self.get_clock().now().to_msg()
        #t.header.stamp.sec = 0
        #t.header.stamp.nanosec = 0
        t.header.frame_id = 'odom'           
        t.child_frame_id = 'base_link' #anciennement 'link' à tester 

        spawn_x = 176.0 #176.0, 170.0
        spawn_y = -135.0 #-135.0, 120.0
        
        # On ajoute le décalage aux coordonnées traduites
        t.transform.translation.x = float(msg.position[1]) + spawn_x
        t.transform.translation.y = float(msg.position[0]) + spawn_y
        t.transform.translation.z = float(-msg.position[2])

        #t.transform.rotation.w = float(msg.q[0])
        #t.transform.rotation.x = float(msg.q[1])
        #t.transform.rotation.y = float(msg.q[2])
        #t.transform.rotation.z = float(msg.q[3])

        s = 1.0 / math.sqrt(2.0)
        qw, qx, qy, qz = msg.q[0], msg.q[1], msg.q[2], msg.q[3]
        t.transform.rotation.w = float(-s * (qx + qy))
        t.transform.rotation.x = float(s * (qw + qz))
        t.transform.rotation.y = float(s * (qw - qz))
        t.transform.rotation.z = float(s * (qy - qx))
        self.tf_broadcaster.sendTransform(t)
        #self.tf_broadcaster.sendTransform(t)
        
def main(args=None):
    rclpy.init(args=args)
    node = DroneTfBroadcaster()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()