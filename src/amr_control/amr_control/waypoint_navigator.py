import math
import time
import rclpy

from rclpy.node import Node
from rclpy.action import ActionClient
from nav2_msgs.action import NavigateToPose
from action_msgs.msg import GoalStatus


class WaypointNavigator(Node):

    def __init__(self):
        super().__init__('waypoint_navigator')

        # Nav2 action client
        self.nav_client = ActionClient(
            self,
            NavigateToPose,
            '/navigate_to_pose'
        )

        # Waypoints: name, x, y, yaw in degrees
        self.waypoints = [
            ('WP1', 3.5, 0.0, 90.0),
            ('WP2', 3.5, 3.5, 180.0),
            ('WP3', -3.5, 3.5, -90.0),
            ('WP4', -3.5, -3.5, 0.0),
            ('WP5', 3.5, -3.5, 90.0),
            ('HOME', 0.0, 0.0, 0.0)
        ]

        # Mission variables
        self.current_index = 0
        self.successful_goals = 0
        self.failed_goals = 0

        self.mission_start = None
        self.goal_start = None
        self.goal_handle = None

        self.mission_finished = False
        self.last_feedback_time = 0.0

        self.get_logger().info(
            'Waypoint Navigator Initialized'
        )

    def current_time(self):
        return self.get_clock().now().nanoseconds / 1e9

    def start_mission(self):

        self.get_logger().info(
            'Waiting for Nav2 action server...'
        )

        while rclpy.ok():

            if self.nav_client.wait_for_server(
                timeout_sec=2.0
            ):
                break

        if not rclpy.ok():
            return

        self.mission_start = self.current_time()

        self.get_logger().info(
            f'[MISSION] Starting mission with '
            f'{len(self.waypoints)} waypoints'
        )

        self.send_next_goal()

    def send_next_goal(self):

        if self.current_index >= len(self.waypoints):
            self.finish_mission()
            return

        name, x, y, yaw_deg = (
            self.waypoints[self.current_index]
        )

        yaw = math.radians(yaw_deg)

        goal = NavigateToPose.Goal()

        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = (
            self.get_clock().now().to_msg()
        )

        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        goal.pose.pose.position.z = 0.0

        # Convert yaw into quaternion
        goal.pose.pose.orientation.z = math.sin(yaw / 2)
        goal.pose.pose.orientation.w = math.cos(yaw / 2)

        self.goal_start = self.current_time()
        self.last_feedback_time = self.goal_start

        self.get_logger().info(
            f'[GOAL] {name}: '
            f'x={x:.2f}, y={y:.2f}, yaw={yaw_deg:.1f}'
        )

        future = self.nav_client.send_goal_async(
            goal,
            feedback_callback=self.feedback_callback
        )

        future.add_done_callback(
            self.goal_response_callback
        )

    def goal_response_callback(self, future):

        try:
            self.goal_handle = future.result()

        except Exception as error:

            self.handle_failure(str(error))
            return

        if not self.goal_handle.accepted:

            self.handle_failure('Goal rejected')
            return

        self.get_logger().info(
            '[NAVIGATION] Goal accepted'
        )

        result_future = (
            self.goal_handle.get_result_async()
        )

        result_future.add_done_callback(
            self.result_callback
        )

    def feedback_callback(self, feedback_msg):

        feedback = feedback_msg.feedback

        now = self.current_time()

        # Display feedback every 5 simulation seconds
        if now - self.last_feedback_time < 5.0:
            return

        self.last_feedback_time = now

        self.get_logger().info(
            f'[FEEDBACK] Distance remaining: '
            f'{feedback.distance_remaining:.2f} m | '
            f'Recoveries: {feedback.number_of_recoveries}'
        )

    def result_callback(self, future):

        try:
            result = future.result()

        except Exception as error:

            self.handle_failure(str(error))
            return

        name = self.waypoints[self.current_index][0]

        duration = self.current_time() - self.goal_start

        self.goal_handle = None

        if result.status == GoalStatus.STATUS_SUCCEEDED:

            self.successful_goals += 1

            self.get_logger().info(
                f'[SUCCESS] {name} reached '
                f'in {duration:.2f} seconds'
            )

            self.current_index += 1

            self.send_next_goal()

        else:

            self.handle_failure(
                f'Navigation status: {result.status}'
            )

    def handle_failure(self, reason):

        self.failed_goals += 1

        name = self.waypoints[self.current_index][0]

        self.get_logger().error(
            f'[FAILED] {name}: {reason}'
        )

        # Stop the mission if a waypoint fails
        self.finish_mission()

    def finish_mission(self):

        duration = (
            self.current_time() - self.mission_start
        )

        total_attempts = (
            self.successful_goals + self.failed_goals
        )

        success_rate = 0.0

        if total_attempts > 0:

            success_rate = (
                self.successful_goals / total_attempts
            ) * 100

        self.get_logger().info(
            '======================================'
        )

        if self.successful_goals == len(self.waypoints):

            self.get_logger().info(
                '[MISSION] COMPLETED SUCCESSFULLY'
            )

        else:

            self.get_logger().warn(
                '[MISSION] INCOMPLETE'
            )

        self.get_logger().info(
            f'[STATISTICS] Planned waypoints: '
            f'{len(self.waypoints)}'
        )

        self.get_logger().info(
            f'[STATISTICS] Successful goals: '
            f'{self.successful_goals}'
        )

        self.get_logger().info(
            f'[STATISTICS] Failed goals: '
            f'{self.failed_goals}'
        )

        self.get_logger().info(
            f'[STATISTICS] Success rate: '
            f'{success_rate:.2f}%'
        )

        self.get_logger().info(
            f'[STATISTICS] Mission duration: '
            f'{duration:.2f} seconds'
        )

        self.get_logger().info(
            '======================================'
        )

        self.mission_finished = True


def main(args=None):

    rclpy.init(args=args)

    node = WaypointNavigator()

    try:

        node.start_mission()

        while rclpy.ok() and not node.mission_finished:

            rclpy.spin_once(node, timeout_sec=0.1)

    except KeyboardInterrupt:

        pass

    finally:

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()