import math
import rclpy    
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import TwistStamped

def sector_min(ranges, indices):
    valid = [ranges[i] for i in indices if math.isfinite(ranges[i])]
    if not valid:
        return float('inf')
    return min(valid)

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

        ranges = self.scan.ranges

        front_idx = list(range(330, 360)) + list(range(0, 30))
        left_idx = list(range(60, 120))
        right_idx = list(range(240, 300))

        front = sector_min(ranges, front_idx)
        left = sector_min(ranges, left_idx)
        right = sector_min(ranges, right_idx)

        self.get_logger().info(f'F:{front:.2f} L:{left:.2f} R:{right:.2f}')
        safe = self.get_parameter('safe_distance').value
        linear_speed = self.get_parameter('linear_speed').value
        angular_speed = self.get_parameter('angular_speed').value

        
        if front > safe:
            linear = linear_speed
            angular = 0.0
        else:
            linear = 0.0
            if left > right:
                angular = angular_speed
            else:
                angular = -angular_speed

        self.publish_cmd(linear, angular)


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
            if rclpy.ok():
                node.publish_cmd(0.0, 0.0)
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == '__main__':
    main()