import math
import rclpy

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry


class PerformanceMonitor(Node):

    def __init__(self):
        super().__init__('performance_monitor')

        # Position tracking
        self.previous_position = None
        self.previous_time = None

        # Performance variables
        self.total_distance = 0.0
        self.maximum_velocity = 0.0
        self.moving_time = 0.0
        self.stationary_time = 0.0
        self.total_duration = 0.0

        # Movement thresholds
        self.linear_threshold = 0.01
        self.angular_threshold = 0.02

        # Odometry subscriber
        self.subscription = self.create_subscription(
            Odometry,
            '/odom',
            self.odom_callback,
            qos_profile_sensor_data
        )

        # Print statistics every 10 seconds
        self.timer = self.create_timer(
            10.0,
            self.print_statistics
        )

        self.get_logger().info(
            'Performance Monitor Started'
        )

    def odom_callback(self, msg):

        # Current position
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y

        # Current velocity
        linear_velocity = math.hypot(
            msg.twist.twist.linear.x,
            msg.twist.twist.linear.y
        )

        angular_velocity = abs(
            msg.twist.twist.angular.z
        )

        # Odometry timestamp
        current_time = (
            msg.header.stamp.sec
            + msg.header.stamp.nanosec / 1e9
        )

        # Initialize first measurement
        if self.previous_position is None:

            self.previous_position = (x, y)
            self.previous_time = current_time
            return

        dt = current_time - self.previous_time

        # Ignore duplicate timestamps
        if dt == 0:
            return

        # Stop monitoring if simulation time resets
        if dt < 0:
            self.get_logger().error(
                'Simulation time reset. Restart monitor.'
            )
            self.destroy_subscription(self.subscription)
            return

        # Calculate travelled distance
        old_x, old_y = self.previous_position

        distance = math.hypot(
            x - old_x,
            y - old_y
        )

        self.total_distance += distance

        # Update maximum velocity
        self.maximum_velocity = max(
            self.maximum_velocity,
            linear_velocity
        )

        # Calculate moving and stationary time
        if (
            linear_velocity > self.linear_threshold
            or angular_velocity > self.angular_threshold
        ):
            self.moving_time += dt

        else:
            self.stationary_time += dt

        self.total_duration += dt

        # Update previous measurement
        self.previous_position = (x, y)
        self.previous_time = current_time

    def print_statistics(self):

        average_velocity = 0.0
        moving_percentage = 0.0
        stationary_percentage = 0.0

        if self.total_duration > 0:

            average_velocity = (
                self.total_distance / self.total_duration
            )

            moving_percentage = (
                self.moving_time / self.total_duration
            ) * 100

            stationary_percentage = (
                self.stationary_time / self.total_duration
            ) * 100

        self.get_logger().info(
            '======================================'
        )

        self.get_logger().info(
            f'[PERFORMANCE] Total distance: '
            f'{self.total_distance:.3f} m'
        )

        self.get_logger().info(
            f'[PERFORMANCE] Average velocity: '
            f'{average_velocity:.3f} m/s'
        )

        self.get_logger().info(
            f'[PERFORMANCE] Maximum velocity: '
            f'{self.maximum_velocity:.3f} m/s'
        )

        self.get_logger().info(
            f'[PERFORMANCE] Moving time: '
            f'{self.moving_time:.2f} s '
            f'({moving_percentage:.2f}%)'
        )

        self.get_logger().info(
            f'[PERFORMANCE] Stationary time: '
            f'{self.stationary_time:.2f} s '
            f'({stationary_percentage:.2f}%)'
        )

        self.get_logger().info(
            f'[PERFORMANCE] Total duration: '
            f'{self.total_duration:.2f} s'
        )

        self.get_logger().info(
            '======================================'
        )


def main(args=None):

    rclpy.init(args=args)

    node = PerformanceMonitor()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:

        node.print_statistics()
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()