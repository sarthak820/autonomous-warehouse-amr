import math

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist


class ObstacleAvoidance(Node):

    def __init__(self):
        super().__init__('obstacle_avoidance')

        # ----------------------------------
        # ROS 2 Publisher and Subscriber
        # ----------------------------------

        # Publisher: Send velocity commands
        self.publisher = self.create_publisher(
            Twist,
            '/cmd_vel',
            10
        )

        # Subscriber: Receive LiDAR data
        self.subscription = self.create_subscription(
            LaserScan,
            '/scan',
            self.lidar_callback,
            10
        )

        # ----------------------------------
        # Robot Settings
        # ----------------------------------

        self.obstacle_distance = 0.5
        self.clearance_distance = 0.7

        self.robot_speed = 0.1
        self.turn_speed = 0.3

        # ----------------------------------
        # LiDAR Variables
        # ----------------------------------

        self.front_distance = float('inf')
        self.left_distance = float('inf')
        self.right_distance = float('inf')

        self.last_scan_time = None
        self.scan_valid = False

        self.left_valid = False
        self.right_valid = False

        # ----------------------------------
        # Robot State
        # ----------------------------------

        # Possible states: FORWARD, TURNING
        self.state = 'FORWARD'

        # 1 = left, -1 = right
        self.turn_direction = 1

        # ----------------------------------
        # Control Timer
        # ----------------------------------

        # Run control logic every 0.1 seconds
        self.timer = self.create_timer(
            0.1,
            self.control_robot
        )

        self.get_logger().info(
            'Autonomous obstacle avoidance started'
        )

    # ======================================
    # LiDAR Callback
    # ======================================

    def lidar_callback(self, msg):

        front_ranges = []
        left_ranges = []
        right_ranges = []

        front_valid_beams = 0
        left_valid_beams = 0
        right_valid_beams = 0

        # Read each LiDAR measurement
        for i, distance in enumerate(msg.ranges):

            angle = (
                msg.angle_min
                + i * msg.angle_increment
            )

            # Normalize angle to [-pi, pi]
            angle = math.atan2(
                math.sin(angle),
                math.cos(angle)
            )

            # Accept finite readings within sensor limits
            finite_valid = (
                math.isfinite(distance)
                and msg.range_min <= distance <= msg.range_max
            )

            # Positive infinity represents no detected return
            clear_beam = (
                math.isinf(distance)
                and distance > 0
            )

            usable = finite_valid or clear_beam

            # ----------------------------------
            # Front: -30 to +30 degrees
            # ----------------------------------

            if abs(angle) <= math.radians(30):

                if usable:
                    front_valid_beams += 1

                if finite_valid:
                    front_ranges.append(distance)

            # ----------------------------------
            # Left: +30 to +120 degrees
            # ----------------------------------

            elif (
                math.radians(30)
                < angle
                <= math.radians(120)
            ):

                if usable:
                    left_valid_beams += 1

                if finite_valid:
                    left_ranges.append(distance)

            # ----------------------------------
            # Right: -120 to -30 degrees
            # ----------------------------------

            elif (
                math.radians(-120)
                <= angle
                < math.radians(-30)
            ):

                if usable:
                    right_valid_beams += 1

                if finite_valid:
                    right_ranges.append(distance)

        # ----------------------------------
        # Calculate Nearest Obstacles
        # ----------------------------------

        self.front_distance = (
            min(front_ranges)
            if front_ranges
            else float('inf')
        )

        self.left_distance = (
            min(left_ranges)
            if left_ranges
            else float('inf')
        )

        self.right_distance = (
            min(right_ranges)
            if right_ranges
            else float('inf')
        )

        # Check which sectors have usable readings
        self.scan_valid = front_valid_beams > 0
        self.left_valid = left_valid_beams > 0
        self.right_valid = right_valid_beams > 0

        # Record the time of the latest scan
        self.last_scan_time = self.get_clock().now()

    # ======================================
    # Choose Turning Direction
    # ======================================

    def choose_turn_direction(self):

        # If only one side has usable data,
        # prefer that side.
        if self.left_valid and not self.right_valid:
            return 1

        if self.right_valid and not self.left_valid:
            return -1

        # Compare available space
        if self.left_distance >= self.right_distance:
            return 1

        return -1

    # ======================================
    # Robot Control
    # ======================================

    def control_robot(self):

        command = Twist()

        # ----------------------------------
        # Safety Check 1: No LiDAR Data
        # ----------------------------------

        if self.last_scan_time is None:

            self.get_logger().warn(
                'Waiting for LiDAR data',
                throttle_duration_sec=2.0
            )

            self.publisher.publish(command)
            return

        # ----------------------------------
        # Safety Check 2: LiDAR Timeout
        # ----------------------------------

        elapsed = (
            self.get_clock().now()
            - self.last_scan_time
        ).nanoseconds / 1e9

        if elapsed > 0.5 or elapsed < 0:

            self.get_logger().warn(
                'LiDAR timeout - STOP',
                throttle_duration_sec=2.0
            )

            self.publisher.publish(command)
            return

        # ----------------------------------
        # Safety Check 3: Invalid Data
        # ----------------------------------

        if not self.scan_valid:

            self.get_logger().warn(
                'Invalid front LiDAR data - STOP',
                throttle_duration_sec=2.0
            )

            self.publisher.publish(command)
            return

        # ----------------------------------
        # State 1: FORWARD
        # ----------------------------------

        if self.state == 'FORWARD':

            if self.front_distance < self.obstacle_distance:

                # Stop moving forward and select a turn
                self.state = 'TURNING'

                # Require side measurements before turning
                if not (self.left_valid and self.right_valid):

                    self.get_logger().warn(
                        'Missing side LiDAR data - STOP',
                        throttle_duration_sec=2.0
                    )

                    self.publisher.publish(command)
                    return

                self.turn_direction = (
                    self.choose_turn_direction()
                )

                self.get_logger().info(
                    f'Obstacle at {self.front_distance:.2f} m. '
                    f'Turning {"LEFT" if self.turn_direction == 1 else "RIGHT"}'
                )

            else:

                # Move forward
                command.linear.x = self.robot_speed
                command.angular.z = 0.0

                self.get_logger().info(
                    'Path clear - MOVING FORWARD',
                    throttle_duration_sec=2.0
                )

                self.publisher.publish(command)
                return

        # ----------------------------------
        # State 2: TURNING
        # ----------------------------------

        if self.state == 'TURNING':

            # Require both side sectors for safe turning
            if not (self.left_valid and self.right_valid):

                self.get_logger().warn(
                    'Missing side LiDAR data - STOP',
                    throttle_duration_sec=2.0
                )

                self.publisher.publish(command)
                return

            # Keep turning until front has extra clearance
            if self.front_distance >= self.clearance_distance:

                self.state = 'FORWARD'

                self.get_logger().info(
                    'Path clear again - RESUMING'
                )

                # Send zero velocity for this cycle
                self.publisher.publish(command)
                return

            # Rotate in the selected direction
            command.linear.x = 0.0

            command.angular.z = (
                self.turn_speed
                * self.turn_direction
            )

            self.get_logger().info(
                'TURNING LEFT'
                if self.turn_direction == 1
                else 'TURNING RIGHT',
                throttle_duration_sec=2.0
            )

        # ----------------------------------
        # Publish Velocity
        # ----------------------------------

        self.publisher.publish(command)

    # ======================================
    # Stop Robot
    # ======================================

    def stop_robot(self):

        command = Twist()

        for _ in range(10):
            self.publisher.publish(command)

        self.get_logger().info(
            'Robot stopped'
        )


# ==========================================
# Main Function
# ==========================================

def main(args=None):

    rclpy.init(args=args)

    node = ObstacleAvoidance()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:

        node.stop_robot()
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
