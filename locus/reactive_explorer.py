import math
import rclpy    
from rclpy.duration import Duration
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import TwistStamped

def best_direction(ranges, window=15, step=10, max_angle=120, cap=3.5):

    best_angle = 0
    best_score = (-1.0, 0)

    for center in range(-max_angle, max_angle + 1, step):
        indices = [(center + k) % 360 for k in range(-window, window + 1)]
        clearance = min(sector_min(ranges, indices), cap)
        
        score = (clearance, -abs(center))
        if score > best_score:
            best_score = score
            best_angle = center

    return best_angle, best_score[0]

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
        self.state = 'FORWARD'
        self.rotate_end = None
        self.turn_sign = 1.0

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
        safe = self.get_parameter('safe_distance').value
        linear_speed = self.get_parameter('linear_speed').value
        angular_speed = self.get_parameter('angular_speed').value

        now = self.get_clock().now()

        if self.state == 'ROTATE':
            if now >= self.rotate_end:
                self.state = 'FORWARD'
                self.publish_cmd(0.0, 0.0)
            else:
                self.publish_cmd(0.0, self.turn_sign * angular_speed)
            return

        # state == 'FORWARD'
        front_idx = list(range(330, 360)) + list(range(0, 30))
        front = sector_min(ranges, front_idx)

        if front > safe:
            self.publish_cmd(linear_speed, 0.0)
            return

        angle, clearance = best_direction(ranges)
        if clearance <= safe:
            angle = 30  
        angle_rad = math.radians(angle)
        self.turn_sign = 1.0 if angle_rad >= 0 else -1.0
        duration = abs(angle_rad) / angular_speed
        self.rotate_end = now + Duration(seconds=duration)
        self.state = 'ROTATE'
        self.get_logger().info(f'Blocked. Turning {angle} deg (clearance {clearance:.2f} m)')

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