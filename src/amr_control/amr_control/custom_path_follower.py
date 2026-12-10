import time
import rclpy

from rclpy.node import Node
from rclpy.action import ActionClient

from rclpy.qos import (
    QoSProfile,
    ReliabilityPolicy,
    DurabilityPolicy
)

from nav_msgs.msg import Path
from nav2_msgs.action import FollowPath
from action_msgs.msg import GoalStatus


class CustomPathFollower(Node):

    def __init__(self):
        super().__init__('custom_path_follower')

        # Navigation state
        self.state = 'IDLE'
        self.goal_handle = None

        # Performance variables
        self.start_time = None
        self.cancel_start = None
        self.last_feedback_time = 0.0

        self.successful_paths = 0
        self.failed_paths = 0

        # Maximum execution time in simulation seconds
        self.navigation_timeout = 120.0

        # Nav2 FollowPath action client
        self.follow_client = ActionClient(
            self,
            FollowPath,
            '/follow_path'
        )

        # Only receive newly generated paths
        path_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE
        )

        self.path_sub = self.create_subscription(
            Path,
            '/custom_path',
            self.path_callback,
            path_qos
        )

        # Navigation monitoring timer
        self.timer = self.create_timer(
            1.0,
            self.monitor_navigation
        )

        self.get_logger().info(
            'Custom Path Follower Initialized'
        )

        self.get_logger().info(
            'Waiting for a new custom A* path...'
        )

    def current_time(self):

        return self.get_clock().now().nanoseconds / 1e9

    # ==========================================
    # RECEIVE CUSTOM PATH
    # ==========================================

    def path_callback(self, msg):

        # Ignore empty paths
        if len(msg.poses) < 2:
            return

        # Prevent simultaneous navigation goals
        if self.state != 'IDLE':

            self.get_logger().warn(
                'Follower is busy. New path ignored.'
            )
            return

        if msg.header.frame_id != 'map':

            self.get_logger().error(
                'Path must be in the map frame'
            )
            return

        if not self.follow_client.server_is_ready():

            self.get_logger().warn(
                'FollowPath action server unavailable'
            )
            return

        self.get_logger().info(
            f'[PATH] Received {len(msg.poses)} poses'
        )

        self.execute_path(msg)

    # ==========================================
    # EXECUTE PATH
    # ==========================================

    def execute_path(self, path):

        goal = FollowPath.Goal()

        goal.path = path
        goal.controller_id = 'FollowPath'

        # Use the configured default goal checker
        goal.goal_checker_id = ''

        self.state = 'WAITING_FOR_ACCEPTANCE'

        self.start_time = self.current_time()
        self.last_feedback_time = self.start_time

        self.get_logger().info(
            '[NAVIGATION] Sending custom path to Nav2'
        )

        future = self.follow_client.send_goal_async(
            goal,
            feedback_callback=self.feedback_callback
        )

        future.add_done_callback(
            self.goal_response_callback
        )

    # ==========================================
    # GOAL RESPONSE
    # ==========================================

    def goal_response_callback(self, future):

        try:

            self.goal_handle = future.result()

        except Exception as error:

            self.finish_path(False, str(error))
            return

        if not self.goal_handle.accepted:

            self.finish_path(False, 'Path rejected')
            return

        result_future = (
            self.goal_handle.get_result_async()
        )

        result_future.add_done_callback(
            self.result_callback
        )

        # Cancel a late goal acceptance
        if self.state == 'FAULT':

            self.cancel_navigation()
            return

        self.state = 'NAVIGATING'

        self.get_logger().info(
            '[NAVIGATION] Custom path accepted'
        )

    # ==========================================
    # NAVIGATION FEEDBACK
    # ==========================================

    def feedback_callback(self, feedback_msg):

        now = self.current_time()

        if now - self.last_feedback_time < 5.0:
            return

        self.last_feedback_time = now

        feedback = feedback_msg.feedback

        self.get_logger().info(
            f'[FEEDBACK] Distance remaining: '
            f'{feedback.distance_to_goal:.2f} m | '
            f'Speed: {feedback.speed:.3f} m/s'
        )

    # ==========================================
    # NAVIGATION RESULT
    # ==========================================

    def result_callback(self, future):

        try:

            result = future.result()

        except Exception as error:

            self.state = 'FAULT'

            self.get_logger().error(
                f'Unable to confirm navigation result: {error}'
            )
            return

        if result.status == GoalStatus.STATUS_SUCCEEDED:

            self.finish_path(
                True,
                'Destination reached'
            )

        else:

            self.finish_path(
                False,
                f'Navigation status: {result.status} | '
                f'Error code: {result.result.error_code}'
            )

    # ==========================================
    # NAVIGATION MONITORING
    # ==========================================

    def monitor_navigation(self):

        now = self.current_time()

        if self.state == 'WAITING_FOR_ACCEPTANCE':

            if now - self.start_time > 10.0:

                self.state = 'FAULT'

                self.get_logger().error(
                    'Goal acceptance timeout'
                )

        elif self.state == 'NAVIGATING':

            elapsed = now - self.start_time

            if elapsed > self.navigation_timeout:

                self.get_logger().warn(
                    '[TIMEOUT] Cancelling navigation'
                )

                self.cancel_navigation()

        elif self.state == 'CANCELLING':

            if now - self.cancel_start > 15.0:

                self.state = 'FAULT'

                self.get_logger().error(
                    'Cancellation timeout. '
                    'Manual intervention required.'
                )

    # ==========================================
    # CANCEL NAVIGATION
    # ==========================================

    def cancel_navigation(self):

        if self.goal_handle is None:
            return

        self.state = 'CANCELLING'
        self.cancel_start = self.current_time()

        future = self.goal_handle.cancel_goal_async()

        future.add_done_callback(
            self.cancel_response_callback
        )

    def cancel_response_callback(self, future):

        try:

            response = future.result()

            if response.goals_canceling:

                self.get_logger().info(
                    '[CANCEL] Cancellation accepted'
                )

            elif self.state == 'CANCELLING':

                self.state = 'FAULT'

                self.get_logger().error(
                    'Cancellation not accepted'
                )

        except Exception as error:

            self.state = 'FAULT'

            self.get_logger().error(str(error))

    # ==========================================
    # PERFORMANCE STATISTICS
    # ==========================================

    def finish_path(self, success, reason):

        duration = self.current_time() - self.start_time

        if success:

            self.successful_paths += 1

            self.get_logger().info(
                f'[SUCCESS] {reason}'
            )

        else:

            self.failed_paths += 1

            self.get_logger().error(
                f'[FAILED] {reason}'
            )

        total = (
            self.successful_paths
            + self.failed_paths
        )

        success_rate = (
            self.successful_paths / total
        ) * 100

        self.get_logger().info(
            '======================================'
        )

        self.get_logger().info(
            f'[STATISTICS] Execution time: '
            f'{duration:.2f} seconds'
        )

        self.get_logger().info(
            f'[STATISTICS] Successful paths: '
            f'{self.successful_paths}'
        )

        self.get_logger().info(
            f'[STATISTICS] Failed paths: '
            f'{self.failed_paths}'
        )

        self.get_logger().info(
            f'[STATISTICS] Success rate: '
            f'{success_rate:.2f}%'
        )

        self.get_logger().info(
            '======================================'
        )

        self.goal_handle = None
        self.state = 'IDLE'

        self.get_logger().info(
            'Ready for next custom path'
        )


def main(args=None):

    rclpy.init(args=args)

    node = CustomPathFollower()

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