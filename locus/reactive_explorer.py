import rclpy    
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import TwistStamped

class ReactiveExplorer(Node):
    def __init__(self):
        super().__init__('reactive_explorer')

        self.declare_parameter('safe_distance',0.5)
        self.declare_parameter('linear_speed', 0.5)
        self.declare_parameter('angular_speed', 0.5)

        self.scan = None

        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)
        self.cmd_pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)

        self.timer = self.create_timer(0.1, self.control_loop)

        self.get_logger().info('ReactiveExplorer Starts')

    def scan_callback(self, msg: LaserScan):
        self.scan = msg

    def control_loop(self):
        if self.scan is None:
            return

        self.get_logger().info(f'{len(self.scan.ranges)} readings')

    def publish_cmd(self, linear: float, angular: float):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.twist.linear.x = linear
        msg.twist.angular.z = angular
        self.cmd_pub.publish(msg)

def main(args=None):
        rclpy.init(args=args)
        node = ReactiveExplorer()
        try:
            rclpy.spin(node)
        except KeyboardInterrupt:
            pass
        finally:
            node.publish_cmd(0.0, 0.0)
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == '__main__':
    main()