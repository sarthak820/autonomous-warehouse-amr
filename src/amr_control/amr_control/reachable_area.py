import math
from collections import deque

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import QoSProfile, DurabilityPolicy

from nav_msgs.msg import OccupancyGrid
from tf2_ros import Buffer, TransformListener, TransformException


class ReachableArea(Node):

    def __init__(self):
        super().__init__('reachable_area')

        self.latest_map = None

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(
            self.tf_buffer, self
        )

        qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL
        )

        self.map_subscriber = self.create_subscription(
            OccupancyGrid,
            '/map',
            self.map_callback,
            qos
        )

        self.reachable_publisher = self.create_publisher(
            OccupancyGrid,
            '/reachable_area',
            qos
        )

        self.timer = self.create_timer(
            2.0, self.process_map
        )

        self.get_logger().info(
            'BFS Reachable Area Detection Started'
        )

    def map_callback(self, msg):
        self.latest_map = msg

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

        except TransformException:
            return None

    def world_to_grid(self, msg, x, y):

        resolution = msg.info.resolution
        origin = msg.info.origin

        q = origin.orientation

        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y**2 + q.z**2)
        )

        dx = x - origin.position.x
        dy = y - origin.position.y

        grid_x = math.floor(
            (math.cos(yaw) * dx +
             math.sin(yaw) * dy) / resolution
        )

        grid_y = math.floor(
            (-math.sin(yaw) * dx +
             math.cos(yaw) * dy) / resolution
        )

        return grid_x, grid_y

    def find_reachable_area(self, msg, start):

        width = msg.info.width
        height = msg.info.height

        start_x, start_y = start

        if not (
            0 <= start_x < width and
            0 <= start_y < height
        ):
            return set()

        if msg.data[start_y * width + start_x] != 0:
            return set()

        queue = deque([start])
        visited = {start}

        while queue:

            x, y = queue.popleft()

            neighbours = [
                (x + 1, y),
                (x - 1, y),
                (x, y + 1),
                (x, y - 1)
            ]

            for nx, ny in neighbours:

                if not (
                    0 <= nx < width and
                    0 <= ny < height
                ):
                    continue

                if (nx, ny) in visited:
                    continue

                index = ny * width + nx

                if msg.data[index] != 0:
                    continue

                visited.add((nx, ny))
                queue.append((nx, ny))

        return visited

    def publish_reachable_area(self, msg, reachable):

        output = OccupancyGrid()

        output.header = msg.header
        output.info = msg.info

        data = [-1] * len(msg.data)

        for x, y in reachable:
            index = y * msg.info.width + x
            data[index] = 0

        output.data = data

        self.reachable_publisher.publish(output)

    def process_map(self):

        if self.latest_map is None:
            return

        robot_position = self.get_robot_position()

        if robot_position is None:
            return

        msg = self.latest_map

        start = self.world_to_grid(
            msg,
            robot_position[0],
            robot_position[1]
        )

        reachable = self.find_reachable_area(
            msg, start
        )

        total_free = sum(
            1 for value in msg.data if value == 0
        )

        reachable_count = len(reachable)

        if reachable_count == 0:
            self.get_logger().warn(
                'BFS failed: robot cell is not free '
                'or is outside the map'
            )
            return

        unreachable_count = total_free - reachable_count

        percentage = (
            100.0 * reachable_count / total_free
            if total_free > 0 else 0.0
        )

        self.get_logger().info(
            f'Total free cells: {total_free} | '
            f'Reachable: {reachable_count} | '
            f'Unreachable: {unreachable_count} | '
            f'Reachable percentage: {percentage:.2f}%'
        )

        self.publish_reachable_area(msg, reachable)


def main(args=None):

    rclpy.init(args=args)

    node = ReachableArea()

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