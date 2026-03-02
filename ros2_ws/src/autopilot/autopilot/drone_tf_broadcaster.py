import rclpy
from rclpy.node import Node
from px4_msgs.msg import VehicleOdometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster
from rclpy.qos import qos_profile_sensor_data 

class DroneTfBroadcaster(Node):
    def __init__(self):
        super().__init__('drone_tf_broadcaster')
        self.tf_broadcaster = TransformBroadcaster(self)
        
        # On utilise le QoS "Sensor Data" (Best Effort) pour écouter PX4
        self.subscription = self.create_subscription(
            VehicleOdometry,
            '/fmu/out/vehicle_odometry',
            self.odom_callback,
            qos_profile_sensor_data)

    def odom_callback(self, msg):
        t = TransformStamped()
        
        #t.header.stamp = self.get_clock().now().to_msg()
        t.header.stamp.sec = 0
        t.header.stamp.nanosec = 0
        t.header.frame_id = 'map'           
        t.child_frame_id = 'link'

        spawn_x = 176.0 #176.0, 170.0
        spawn_y = -135.0 #-135.0, 120.0
        
        # On ajoute le décalage aux coordonnées traduites
        t.transform.translation.x = float(msg.position[1]) + spawn_x
        t.transform.translation.y = float(msg.position[0]) + spawn_y
        t.transform.translation.z = float(-msg.position[2])

        t.transform.rotation.w = float(msg.q[0])
        t.transform.rotation.x = float(msg.q[1])
        t.transform.rotation.y = float(msg.q[2])
        t.transform.rotation.z = float(msg.q[3])

        self.tf_broadcaster.sendTransform(t)
        self.tf_broadcaster.sendTransform(t)
        
def main(args=None):
    rclpy.init(args=args)
    node = DroneTfBroadcaster()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()