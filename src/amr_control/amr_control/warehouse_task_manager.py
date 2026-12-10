import math
import heapq
import time
import rclpy

from enum import Enum, auto
from rclpy.node import Node
from rclpy.action import ActionClient
from nav2_msgs.action import NavigateToPose
from action_msgs.msg import GoalStatus


class RobotState(Enum):

    IDLE = auto()
    MOVING_TO_PICKUP = auto()
    LOADING = auto()
    MOVING_TO_DELIVERY = auto()
    UNLOADING = auto()
    RETURN_HOME = auto()
    CANCELLING = auto()
    COMPLETED = auto()
    FAULT = auto()


class WarehouseTaskManager(Node):

    def __init__(self):
        super().__init__('warehouse_task_manager')

        # Warehouse station coordinates
        self.stations = {
            'HOME': (0.0, 0.0, 0.0),
            'PICKUP_A': (-3.5, 3.5, -90.0),
            'PICKUP_B': (3.5, 3.5, 180.0),
            'DELIVERY_A': (-3.5, -3.5, 0.0),
            'DELIVERY_B': (3.5, -3.5, 90.0)
        }

        # Priority queue
        self.task_queue = []
        self.task_counter = 0

        self.add_task(
            'TASK_001', 'PICKUP_A', 'DELIVERY_B', 2
        )

        self.add_task(
            'TASK_002', 'PICKUP_B', 'DELIVERY_A', 1
        )

        self.add_task(
            'TASK_003', 'PICKUP_A', 'DELIVERY_A', 3
        )

        self.total_tasks = len(self.task_queue)

        # Robot state
        self.state = RobotState.IDLE
        self.current_task = None
        self.current_station = None

        # Simulated payload
        self.payload_loaded = False

        # Navigation variables
        self.goal_handle = None
        self.goal_pending = False
        self.cancel_requested = False
        self.cancel_start = None

        self.navigation_timeout = 120.0
        self.acceptance_timeout = 10.0
        self.maximum_retries = 2
        self.retry_count = 0

        # Loading and unloading duration
        self.loading_duration = 3.0
        self.unloading_duration = 3.0

        # Performance variables
        self.completed_tasks = 0
        self.failed_tasks = 0
        self.successful_goals = 0
        self.failed_goals = 0
        self.total_retries = 0

        self.mission_start = None
        self.task_start = None
        self.navigation_start = None
        self.state_start = None
        self.last_feedback = 0.0

        self.mission_finished = False

        # Nav2 action client
        self.nav_client = ActionClient(
            self,
            NavigateToPose,
            '/navigate_to_pose'
        )

        # Finite state machine timer
        self.timer = self.create_timer(
            0.5,
            self.state_machine
        )

        self.get_logger().info(
            'Warehouse Task Manager Initialized'
        )

        self.get_logger().info(
            f'[QUEUE] {self.total_tasks} tasks available'
        )

    def current_time(self):

        return self.get_clock().now().nanoseconds / 1e9

    # ==========================================
    # PRIORITY QUEUE
    # ==========================================

    def add_task(self, task_id, pickup, delivery, priority):

        task = {
            'id': task_id,
            'pickup': pickup,
            'delivery': delivery,
            'priority': priority
        }

        heapq.heappush(
            self.task_queue,
            (priority, self.task_counter, task)
        )

        self.task_counter += 1

    # ==========================================
    # STATE TRANSITION
    # ==========================================

    def change_state(self, new_state):

        self.get_logger().info(
            f'[STATE] {self.state.name} -> '
            f'{new_state.name}'
        )

        self.state = new_state
        self.state_start = self.current_time()

    # ==========================================
    # FINITE STATE MACHINE
    # ==========================================

    def state_machine(self):

        now = self.current_time()

        if self.state == RobotState.IDLE:

            if not self.nav_client.server_is_ready():
                return

            if now <= 0.0:
                return

            if self.mission_start is None:

                self.mission_start = now

                self.get_logger().info(
                    '[MISSION] Warehouse mission started'
                )

            self.select_next_task()

        elif self.state == RobotState.LOADING:

            if now - self.state_start >= self.loading_duration:

                self.payload_loaded = True

                self.get_logger().info(
                    '[PICKUP] Payload loaded'
                )

                self.change_state(
                    RobotState.MOVING_TO_DELIVERY
                )

                self.retry_count = 0

                self.navigate_to(
                    self.current_task['delivery']
                )

        elif self.state == RobotState.UNLOADING:

            if now - self.state_start >= self.unloading_duration:

                self.payload_loaded = False

                self.get_logger().info(
                    '[DELIVERY] Payload unloaded'
                )

                self.complete_task()

        elif self.state in (
            RobotState.MOVING_TO_PICKUP,
            RobotState.MOVING_TO_DELIVERY,
            RobotState.RETURN_HOME
        ):

            self.monitor_navigation()

        elif self.state == RobotState.CANCELLING:

            if time.monotonic() - self.cancel_start > 15.0:

                self.enter_fault(
                    'Cancellation timeout. '
                    'Stop simulation if robot is moving.'
                )

    # ==========================================
    # TASK SELECTION
    # ==========================================

    def select_next_task(self):

        if not self.task_queue:

            self.get_logger().info(
                '[QUEUE] All transportation tasks processed'
            )

            self.change_state(
                RobotState.RETURN_HOME
            )

            self.retry_count = 0

            self.navigate_to('HOME')
            return

        _, _, self.current_task = heapq.heappop(
            self.task_queue
        )

        self.task_start = self.current_time()
        self.retry_count = 0

        self.get_logger().info(
            f"[TASK] Selected {self.current_task['id']} | "
            f"Priority: {self.current_task['priority']}"
        )

        self.get_logger().info(
            f"[TASK] {self.current_task['pickup']} -> "
            f"{self.current_task['delivery']}"
        )

        self.change_state(
            RobotState.MOVING_TO_PICKUP
        )

        self.navigate_to(
            self.current_task['pickup']
        )

    # ==========================================
    # NAVIGATION
    # ==========================================

    def navigate_to(self, station):

        self.current_station = station

        if not self.nav_client.server_is_ready():

            self.enter_fault(
                'Navigation action server unavailable'
            )
            return

        x, y, yaw_deg = self.stations[station]

        yaw = math.radians(yaw_deg)

        goal = NavigateToPose.Goal()

        goal.pose.header.frame_id = 'map'

        goal.pose.header.stamp = (
            self.get_clock().now().to_msg()
        )

        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y

        goal.pose.pose.orientation.z = math.sin(yaw / 2)
        goal.pose.pose.orientation.w = math.cos(yaw / 2)

        self.navigation_start = self.current_time()
        self.last_feedback = self.navigation_start

        self.acceptance_start = time.monotonic()
        self.goal_pending = True
        self.cancel_requested = False

        self.get_logger().info(
            f'[NAVIGATION] Moving to {station}'
        )

        future = self.nav_client.send_goal_async(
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

        self.goal_pending = False

        try:

            self.goal_handle = future.result()

        except Exception as error:

            self.enter_fault(
                f'Unknown goal acceptance state: {error}'
            )
            return

        if not self.goal_handle.accepted:

            self.goal_handle = None

            if self.state != RobotState.FAULT:

                self.handle_navigation_failure(
                    'Goal rejected'
                )

            return

        result_future = (
            self.goal_handle.get_result_async()
        )

        result_future.add_done_callback(
            self.result_callback
        )

        if self.state == RobotState.FAULT:

            self.goal_handle.cancel_goal_async()
            return

        self.get_logger().info(
            '[NAVIGATION] Goal accepted'
        )

    # ==========================================
    # NAVIGATION FEEDBACK
    # ==========================================

    def feedback_callback(self, feedback_msg):

        now = self.current_time()

        if now - self.last_feedback < 5.0:
            return

        self.last_feedback = now

        feedback = feedback_msg.feedback

        self.get_logger().info(
            f'[FEEDBACK] Station: {self.current_station} | '
            f'Distance: {feedback.distance_remaining:.2f} m | '
            f'Recoveries: {feedback.number_of_recoveries}'
        )

    # ==========================================
    # NAVIGATION RESULT
    # ==========================================

    def result_callback(self, future):

        try:

            result = future.result()

        except Exception as error:

            self.enter_fault(
                f'Unknown navigation result: {error}'
            )
            return

        self.goal_handle = None

        if self.state == RobotState.FAULT:
            return

        if self.state == RobotState.CANCELLING:

            self.state = self.previous_navigation_state

        if result.status == GoalStatus.STATUS_SUCCEEDED:

            self.successful_goals += 1

            self.get_logger().info(
                f'[SUCCESS] {self.current_station} reached'
            )

            if self.state == RobotState.MOVING_TO_PICKUP:

                self.change_state(RobotState.LOADING)

                self.get_logger().info(
                    '[PICKUP] Loading payload...'
                )

            elif self.state == RobotState.MOVING_TO_DELIVERY:

                self.change_state(RobotState.UNLOADING)

                self.get_logger().info(
                    '[DELIVERY] Unloading payload...'
                )

            elif self.state == RobotState.RETURN_HOME:

                self.finish_mission()

        else:

            self.handle_navigation_failure(
                f'Navigation status: {result.status}'
            )

    # ==========================================
    # TIMEOUT MONITORING
    # ==========================================

    def monitor_navigation(self):

        if self.goal_pending:

            elapsed = (
                time.monotonic() - self.acceptance_start
            )

            if elapsed > self.acceptance_timeout:

                self.enter_fault(
                    'Goal acceptance timeout'
                )

            return

        if self.goal_handle is None:
            return

        elapsed = (
            self.current_time() - self.navigation_start
        )

        if elapsed > self.navigation_timeout:

            self.get_logger().warn(
                '[TIMEOUT] Cancelling current goal'
            )

            self.previous_navigation_state = self.state

            self.change_state(RobotState.CANCELLING)

            self.cancel_start = time.monotonic()

            future = self.goal_handle.cancel_goal_async()

            future.add_done_callback(
                self.cancel_response_callback
            )

    def cancel_response_callback(self, future):

        if self.state != RobotState.CANCELLING:
            return

        try:

            response = future.result()

            if not response.goals_canceling:

                self.get_logger().warn(
                    'Cancellation not confirmed. '
                    'Waiting for terminal result.'
                )

        except Exception as error:

            self.get_logger().error(
                f'Cancellation request failed: {error}'
            )

    # ==========================================
    # FAILURE HANDLING AND RETRIES
    # ==========================================

    def handle_navigation_failure(self, reason):

        self.failed_goals += 1

        self.get_logger().error(
            f'[FAILED] {reason}'
        )

        if self.retry_count < self.maximum_retries:

            self.retry_count += 1
            self.total_retries += 1

            self.get_logger().warn(
                f'[RETRY] Attempt {self.retry_count}/'
                f'{self.maximum_retries}'
            )

            self.navigate_to(self.current_station)

        else:

            if self.current_task is not None:

                self.failed_tasks += 1

            self.enter_fault(
                'Maximum navigation retries exceeded'
            )

    # ==========================================
    # TASK COMPLETION
    # ==========================================

    def complete_task(self):

        self.completed_tasks += 1

        duration = (
            self.current_time() - self.task_start
        )

        self.get_logger().info(
            f"[TASK COMPLETED] {self.current_task['id']} | "
            f"Duration: {duration:.2f} seconds"
        )

        self.current_task = None

        self.change_state(RobotState.IDLE)

    # ==========================================
    # FAULT HANDLING
    # ==========================================

    def enter_fault(self, reason):

        self.change_state(RobotState.FAULT)

        self.get_logger().error(
            f'[FAULT] {reason}'
        )

        self.get_logger().error(
            f'[PAYLOAD] Loaded: {self.payload_loaded}'
        )

        self.print_statistics()

        # Remain alive to process late action responses.
        # Do not dispatch additional tasks.

    # ==========================================
    # MISSION COMPLETION
    # ==========================================

    def finish_mission(self):

        self.change_state(RobotState.COMPLETED)

        self.get_logger().info(
            '[MISSION] COMPLETED SUCCESSFULLY'
        )

        self.print_statistics()

        self.mission_finished = True

    def print_statistics(self):

        duration = 0.0

        if self.mission_start is not None:

            duration = (
                self.current_time() - self.mission_start
            )

        success_rate = (
            self.completed_tasks / self.total_tasks
        ) * 100

        self.get_logger().info(
            '======================================'
        )

        self.get_logger().info(
            f'[STATISTICS] Total tasks: {self.total_tasks}'
        )

        self.get_logger().info(
            f'[STATISTICS] Completed tasks: '
            f'{self.completed_tasks}'
        )

        self.get_logger().info(
            f'[STATISTICS] Failed tasks: '
            f'{self.failed_tasks}'
        )

        self.get_logger().info(
            f'[STATISTICS] Pending tasks: '
            f'{len(self.task_queue)}'
        )

        self.get_logger().info(
            f'[STATISTICS] Successful navigation goals: '
            f'{self.successful_goals}'
        )

        self.get_logger().info(
            f'[STATISTICS] Failed navigation goals: '
            f'{self.failed_goals}'
        )

        self.get_logger().info(
            f'[STATISTICS] Total retries: '
            f'{self.total_retries}'
        )

        self.get_logger().info(
            f'[STATISTICS] Task completion rate: '
            f'{success_rate:.2f}%'
        )

        self.get_logger().info(
            f'[STATISTICS] Mission duration: '
            f'{duration:.2f} seconds'
        )

        self.get_logger().info(
            '======================================'
        )


def main(args=None):

    rclpy.init(args=args)

    node = WarehouseTaskManager()

    try:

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