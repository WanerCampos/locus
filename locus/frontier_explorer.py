import math
from collections import deque

import rclpy
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from tf2_ros import Buffer, TransformException, TransformListener


def find_frontiers(data, width, height):
    """Return (x, y) grid cells that are free and touch unknown space."""
    frontiers = []
    for y in range(1, height - 1):
        for x in range(1, width - 1):
            if data[y * width + x] != 0:
                continue
            neighbors = (
                data[y * width + x - 1],
                data[y * width + x + 1],
                data[(y - 1) * width + x],
                data[(y + 1) * width + x],
            )
            if -1 in neighbors:
                frontiers.append((x, y))
    return frontiers


def cluster_frontiers(frontiers, min_size=8):
    """Group adjacent frontier cells; drop clusters smaller than min_size."""
    remaining = set(frontiers)
    clusters = []

    while remaining:
        start = remaining.pop()
        cluster = [start]
        queue = deque([start])

        while queue:
            cx, cy = queue.popleft()
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    neighbor = (cx + dx, cy + dy)
                    if neighbor in remaining:
                        remaining.remove(neighbor)
                        cluster.append(neighbor)
                        queue.append(neighbor)

        if len(cluster) >= min_size:
            clusters.append(cluster)

    return clusters


def cluster_target(cluster):
    """Return the cluster cell closest to the cluster's mean position."""
    mean_x = sum(c[0] for c in cluster) / len(cluster)
    mean_y = sum(c[1] for c in cluster) / len(cluster)
    return min(
        cluster,
        key=lambda c: (c[0] - mean_x) ** 2 + (c[1] - mean_y) ** 2)


def has_clearance(data, width, height, cell, radius_cells):
    """True if every cell within radius_cells of `cell` is known and free."""
    cx, cy = cell
    for dy in range(-radius_cells, radius_cells + 1):
        for dx in range(-radius_cells, radius_cells + 1):
            x, y = cx + dx, cy + dy
            if not (0 <= x < width and 0 <= y < height):
                return False
            if data[y * width + x] != 0:
                return False
    return True


def safe_target(cluster, data, width, height, radius_cells=3):
    """Find the free cell with clearance nearest to the cluster target."""
    tx, ty = cluster_target(cluster)
    best = None
    best_d = float('inf')
    for dy in range(-12, 13):
        for dx in range(-12, 13):
            d = dx * dx + dy * dy
            if d >= best_d:
                continue
            cell = (tx + dx, ty + dy)
            if has_clearance(data, width, height, cell, radius_cells):
                best, best_d = cell, d
    return best  # None if no cell qualifies


def cell_to_world(cell, info):
    """Convert a grid cell (x, y) to map-frame meters."""
    x = info.origin.position.x + (cell[0] + 0.5) * info.resolution
    y = info.origin.position.y + (cell[1] + 0.5) * info.resolution
    return x, y


class FrontierExplorer(Node):
    def __init__(self):
        super().__init__('frontier_explorer')

        self.declare_parameter('min_cluster_size', 8)
        self.declare_parameter('min_goal_distance', 0.3)
        self.declare_parameter('blacklist_radius', 0.5)

        self.map = None
        self.busy = False
        self.done = False
        self.current_goal = None
        self.blacklist = []
        self.empty_rounds = 0

        qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, '/map', self.map_callback, qos)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.nav_client = ActionClient(
            self, NavigateToPose, 'navigate_to_pose')
        self.timer = self.create_timer(1.0, self.explore_step)

        self.get_logger().info('FrontierExplorer started')

    def map_callback(self, msg: OccupancyGrid):
        self.map = msg

    def get_robot_xy(self):
        try:
            t = self.tf_buffer.lookup_transform(
                'map', 'base_link', rclpy.time.Time())
        except TransformException:
            return None
        return t.transform.translation.x, t.transform.translation.y

    def explore_step(self):
        if self.busy or self.done or self.map is None:
            return
        if not self.nav_client.server_is_ready():
            self.get_logger().info(
                'Waiting for Nav2...', throttle_duration_sec=5.0)
            return
        robot = self.get_robot_xy()
        if robot is None:
            return

        min_size = self.get_parameter('min_cluster_size').value
        min_dist = self.get_parameter('min_goal_distance').value
        bl_radius = self.get_parameter('blacklist_radius').value

        info = self.map.info
        data = self.map.data
        frontiers = find_frontiers(data, info.width, info.height)
        clusters = cluster_frontiers(frontiers, min_size)

        self.get_logger().info(
            f'{len(frontiers)} cells, {len(clusters)} clusters')
        candidates = []
        for cluster in clusters:
            cell = safe_target(cluster, data, info.width, info.height)
            if cell is None:
                continue
            wx, wy = cell_to_world(cell, info)
            dist = math.hypot(wx - robot[0], wy - robot[1])
            if dist < min_dist:
                continue
            if any(math.hypot(wx - bx, wy - by) < bl_radius
                   for bx, by in self.blacklist):
                continue
            candidates.append((dist, wx, wy))

        if not candidates:
            self.empty_rounds += 1
            if self.empty_rounds >= 15:
                self.get_logger().info(
                    'No reachable frontiers left. Exploration finished.')
                self.done = True
            else:
                self.get_logger().info(
                    'No candidates, clearing blacklist and retrying')
                self.blacklist.clear()
            return
        self.empty_rounds = 0

        _, wx, wy = min(candidates)
        self.send_goal(wx, wy, len(candidates))

    def send_goal(self, x, y, n_candidates):
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        goal.pose.pose.orientation.w = 1.0

        self.busy = True
        self.current_goal = (x, y)
        self.get_logger().info(
            f'Going to ({x:.2f}, {y:.2f}) [{n_candidates} candidates]')
        future = self.nav_client.send_goal_async(goal)
        future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        handle = future.result()
        if not handle.accepted:
            self.get_logger().warn('Goal rejected by Nav2')
            self.finish_goal(success=False)
            return
        handle.get_result_async().add_done_callback(self.result_callback)

    def result_callback(self, future):
        status = future.result().status
        if status != GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().warn(f'Goal failed with status {status}')
        self.finish_goal(success=(status == GoalStatus.STATUS_SUCCEEDED))

    def finish_goal(self, success):
        if not success:
            self.blacklist.append(self.current_goal)
        self.busy = False
        self.explore_step()  # next goal right away


def main(args=None):
    rclpy.init(args=args)
    node = FrontierExplorer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
