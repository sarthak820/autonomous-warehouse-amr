import math
import heapq
import time
import rclpy

from rclpy.node import Node
from rclpy.time import Time

from rclpy.qos import (
    QoSProfile,
    ReliabilityPolicy,
    DurabilityPolicy
)

from nav_msgs.msg import OccupancyGrid, Path
from geometry_msgs.msg import PoseStamped, PointStamped

from tf2_ros import (
    Buffer,
    TransformListener,
    TransformException
)


class CustomAStarPlanner(Node):

    def __init__(self):
        super().__init__('custom_astar_planner')

        self.map_data = None
        self.blocked = set()

        self.width = 0
        self.height = 0
        self.resolution = 0.05

        self.origin_x = 0.0
        self.origin_y = 0.0
        self.origin_yaw = 0.0

        # Robot safety clearance
        self.inflation_radius = 0.30

        # TF2 listener
        self.tf_buffer = Buffer()

        self.tf_listener = TransformListener(
            self.tf_buffer,
            self
        )

        # Map QoS
        map_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL
        )

        # Subscribe to saved occupancy map
        self.map_sub = self.create_subscription(
            OccupancyGrid,
            '/map',
            self.map_callback,
            map_qos
        )

        # Receive goal from RViz Publish Point
        self.goal_sub = self.create_subscription(
            PointStamped,
            '/clicked_point',
            self.goal_callback,
            10
        )

        # Publish calculated path
        self.path_pub = self.create_publisher(
            Path,
            '/custom_path',
            map_qos
        )

        self.get_logger().info(
            'Custom A* Planner Initialized'
        )

    # ==========================================
    # MAP PROCESSING
    # ==========================================

    def map_callback(self, msg):

        self.map_data = msg.data

        self.width = msg.info.width
        self.height = msg.info.height
        self.resolution = msg.info.resolution

        self.origin_x = msg.info.origin.position.x
        self.origin_y = msg.info.origin.position.y

        q = msg.info.origin.orientation

        self.origin_yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        )

        self.inflate_obstacles()

        self.get_logger().info(
            f'[MAP] Size: {self.width} x {self.height}'
        )

        self.get_logger().info(
            f'[MAP] Resolution: {self.resolution} m'
        )

        self.get_logger().info(
            f'[MAP] Blocked cells: {len(self.blocked)}'
        )

    # ==========================================
    # OBSTACLE INFLATION
    # ==========================================

    def inflate_obstacles(self):

        self.blocked = set()

        radius = math.ceil(
            self.inflation_radius / self.resolution
        )

        offsets = []

        for dy in range(-radius, radius + 1):

            for dx in range(-radius, radius + 1):

                distance = math.hypot(
                    dx, dy
                ) * self.resolution

                if distance <= self.inflation_radius:

                    offsets.append((dx, dy))

        for y in range(self.height):

            for x in range(self.width):

                index = y * self.width + x

                # Treat occupied and unknown cells as blocked
                if self.map_data[index] != 0:

                    for dx, dy in offsets:

                        nx = x + dx
                        ny = y + dy

                        if self.in_bounds(nx, ny):

                            self.blocked.add((nx, ny))

    # ==========================================
    # COORDINATE CONVERSION
    # ==========================================

    def world_to_grid(self, wx, wy):

        dx = wx - self.origin_x
        dy = wy - self.origin_y

        c = math.cos(self.origin_yaw)
        s = math.sin(self.origin_yaw)

        local_x = c * dx + s * dy
        local_y = -s * dx + c * dy

        gx = math.floor(
            local_x / self.resolution
        )

        gy = math.floor(
            local_y / self.resolution
        )

        return gx, gy

    def grid_to_world(self, gx, gy):

        local_x = (gx + 0.5) * self.resolution
        local_y = (gy + 0.5) * self.resolution

        c = math.cos(self.origin_yaw)
        s = math.sin(self.origin_yaw)

        wx = self.origin_x + c * local_x - s * local_y
        wy = self.origin_y + s * local_x + c * local_y

        return wx, wy

    def in_bounds(self, x, y):

        return (
            0 <= x < self.width
            and 0 <= y < self.height
        )

    def is_free(self, cell):

        x, y = cell

        return (
            self.in_bounds(x, y)
            and cell not in self.blocked
        )

    # ==========================================
    # ROBOT POSITION
    # ==========================================

    def get_robot_position(self):

        try:

            transform = self.tf_buffer.lookup_transform(
                'map',
                'my_amr/base_link',
                Time()
            )

            return (
                transform.transform.translation.x,
                transform.transform.translation.y
            )

        except TransformException as error:

            self.get_logger().warn(str(error))

            return None

    # ==========================================
    # A* HEURISTIC
    # ==========================================

    def heuristic(self, current, goal):

        dx = abs(current[0] - goal[0])
        dy = abs(current[1] - goal[1])

        # Octile distance for eight-direction movement
        return (
            max(dx, dy)
            + (math.sqrt(2) - 1) * min(dx, dy)
        )

    # ==========================================
    # NEIGHBOUR GENERATION
    # ==========================================

    def get_neighbours(self, cell):

        x, y = cell

        directions = [
            (1, 0),
            (-1, 0),
            (0, 1),
            (0, -1),
            (1, 1),
            (1, -1),
            (-1, 1),
            (-1, -1)
        ]

        for dx, dy in directions:

            neighbour = (x + dx, y + dy)

            if not self.is_free(neighbour):
                continue

            # Prevent diagonal corner cutting
            if dx != 0 and dy != 0:

                if not self.is_free((x + dx, y)):
                    continue

                if not self.is_free((x, y + dy)):
                    continue

            movement_cost = math.hypot(dx, dy)

            yield neighbour, movement_cost

    # ==========================================
    # CUSTOM A* ALGORITHM
    # ==========================================

    def astar(self, start, goal):

        open_set = []

        heapq.heappush(
            open_set,
            (self.heuristic(start, goal), start)
        )

        came_from = {}

        g_score = {start: 0.0}

        closed_set = set()

        while open_set:

            _, current = heapq.heappop(open_set)

            if current in closed_set:
                continue

            closed_set.add(current)

            if current == goal:

                path = [current]

                while current in came_from:

                    current = came_from[current]

                    path.append(current)

                path.reverse()

                return path, len(closed_set)

            for neighbour, cost in self.get_neighbours(current):

                if neighbour in closed_set:
                    continue

                tentative_g = g_score[current] + cost

                if tentative_g < g_score.get(
                    neighbour, float('inf')
                ):

                    came_from[neighbour] = current

                    g_score[neighbour] = tentative_g

                    f_score = (
                        tentative_g
                        + self.heuristic(neighbour, goal)
                    )

                    heapq.heappush(
                        open_set,
                        (f_score, neighbour)
                    )

        return None, len(closed_set)

    # ==========================================
    # PATH PUBLICATION
    # ==========================================

    def publish_path(self, grid_path):

        path_msg = Path()

        path_msg.header.frame_id = 'map'

        path_msg.header.stamp = (
            self.get_clock().now().to_msg()
        )

        for i, cell in enumerate(grid_path):

            wx, wy = self.grid_to_world(*cell)

            pose = PoseStamped()

            pose.header = path_msg.header

            pose.pose.position.x = wx
            pose.pose.position.y = wy
            pose.pose.position.z = 0.0

            yaw = 0.0

            if len(grid_path) > 1:

                if i < len(grid_path) - 1:

                    nx, ny = self.grid_to_world(
                        *grid_path[i + 1]
                    )

                    yaw = math.atan2(ny - wy, nx - wx)

                else:

                    px, py = self.grid_to_world(
                        *grid_path[i - 1]
                    )

                    yaw = math.atan2(wy - py, wx - px)

            pose.pose.orientation.z = math.sin(yaw / 2)
            pose.pose.orientation.w = math.cos(yaw / 2)

            path_msg.poses.append(pose)

        self.path_pub.publish(path_msg)

    # ==========================================
    # GOAL CALLBACK
    # ==========================================

    def goal_callback(self, msg):

        # Clear any previous path
        self.publish_path([])

        if self.map_data is None:

            self.get_logger().warn('Map unavailable')
            return

        if msg.header.frame_id != 'map':

            self.get_logger().warn(
                'Goal must be in the map frame'
            )
            return

        robot = self.get_robot_position()

        if robot is None:
            return

        goal_x = msg.point.x
        goal_y = msg.point.y

        start = self.world_to_grid(*robot)

        goal = self.world_to_grid(
            goal_x, goal_y
        )

        self.get_logger().info(
            f'[START] World: {robot} | Grid: {start}'
        )

        self.get_logger().info(
            f'[GOAL] World: ({goal_x:.2f}, {goal_y:.2f})'
            f' | Grid: {goal}'
        )

        if not self.is_free(start):

            self.get_logger().error(
                'Start cell is blocked'
            )
            return

        if not self.is_free(goal):

            self.get_logger().error(
                'Goal cell is blocked'
            )
            return

        start_time = time.perf_counter()

        path, expanded = self.astar(start, goal)

        planning_time = (
            time.perf_counter() - start_time
        ) * 1000

        if path is None:

            self.get_logger().error(
                '[A*] No valid path found'
            )
            return

        path_length = 0.0

        for i in range(1, len(path)):

            dx = path[i][0] - path[i - 1][0]
            dy = path[i][1] - path[i - 1][1]

            path_length += (
                math.hypot(dx, dy)
                * self.resolution
            )

        self.publish_path(path)

        self.get_logger().info(
            '======================================'
        )

        self.get_logger().info(
            '[A*] PATH FOUND SUCCESSFULLY'
        )

        self.get_logger().info(
            f'[STATISTICS] Path length: '
            f'{path_length:.3f} m'
        )

        self.get_logger().info(
            f'[STATISTICS] Path cells: {len(path)}'
        )

        self.get_logger().info(
            f'[STATISTICS] Expanded cells: {expanded}'
        )

        self.get_logger().info(
            f'[STATISTICS] Planning time: '
            f'{planning_time:.3f} ms'
        )

        self.get_logger().info(
            '======================================'
        )


def main(args=None):

    rclpy.init(args=args)

    node = CustomAStarPlanner()

    try:

        rclpy.spin(node)

    except KeyboardInterrupt:

        pass

    finally:

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()