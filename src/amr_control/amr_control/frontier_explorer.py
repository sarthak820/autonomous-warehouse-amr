import math
import subprocess
import rclpy

from pathlib import Path
from collections import deque

from rclpy.node import Node
from rclpy.time import Time
from rclpy.action import ActionClient

from nav_msgs.msg import OccupancyGrid
from nav2_msgs.action import NavigateToPose, ComputePathToPose
from geometry_msgs.msg import Point, PoseStamped
from visualization_msgs.msg import Marker
from std_msgs.msg import ColorRGBA
from action_msgs.msg import GoalStatus

from tf2_ros import Buffer, TransformListener, TransformException


class FrontierExplorer(Node):

    def __init__(self):
        super().__init__('frontier_explorer')

        # Frontier parameters
        self.minimum_cluster_size = 3
        self.safe_distance = 0.30
        self.search_distance = 0.80
        self.preferred_clearance = 0.50
        self.candidates_per_cluster = 3
        self.target_clearances = {}
        self.recovery_grace = 10.0
        self.feedback_distance = None
        self.best_feedback_distance = None
        self.feedback_recoveries = 0
        self.last_recovery_time = None
        self.minimum_goal_distance = 0.20

        # Recovery parameters
        self.retry_distance = 0.25
        self.failed_goal_timeout = 120.0
        self.visited_goal_timeout = 30.0

        # Watchdog parameters
        self.minimum_progress = 0.10
        self.minimum_rotation = 0.20
        self.stuck_timeout = 20.0
        self.maximum_navigation_time = 120.0
        self.cancellation_timeout = 15.0

        # Completion parameters
        self.maximum_remaining_frontiers = 20
        self.required_confirmations = 5
        self.minimum_confirmation_duration = 10.0

        self.completion_counter = 0
        self.completion_start_time = None
        self.last_checked_map_version = -1

        # Mission statistics
        self.mission_start_time = None
        self.successful_goals = 0
        self.failed_goal_count = 0
        self.automatic_recoveries = 0
        self.initial_frontier_count = None
        self.final_frontier_count = 0

    
        # Map saving
        self.map_save_process = None

        self.declare_parameter(
            'map_directory',
            str(Path.home() / 'amr_maps')
        )

        self.declare_parameter(
            'map_name',
            'autonomous_warehouse_optimized_map'
        )

        self.map_directory = Path(
            self.get_parameter('map_directory').value
        ).expanduser().resolve()

        self.map_name = self.get_parameter('map_name').value

        self.map_directory.mkdir(
            parents=True,
            exist_ok=True
        )

        # Exploration state
        self.state = 'IDLE'
        self.latest_map = None
        self.selected_goal = None

        self.failed_goals = []
        self.failure_history = []
        self.max_target_failures = 3
        self.blocked_since = None
        self.partial_mission = False
        self.planning_started = None
        self.visited_goals = []

        self.map_version = 0
        self.required_map_version = 0

        # Navigation monitoring
        self.navigation_goal_handle = None
        self.navigation_start_time = None
        self.last_progress_time = None
        self.last_progress_pose = None
        self.cancellation_start_time = None

        # TF
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(
            self.tf_buffer, self
        )

        # Subscriber
        self.subscription = self.create_subscription(
            OccupancyGrid,
            '/map',
            self.map_callback,
            10
        )

        # Publisher
        self.marker_publisher = self.create_publisher(
            Marker,
            '/frontiers',
            10
        )

        # Action clients
        self.planner_client = ActionClient(
            self,
            ComputePathToPose,
            '/compute_path_to_pose'
        )

        self.navigation_client = ActionClient(
            self,
            NavigateToPose,
            '/navigate_to_pose'
        )

        # Main timer
        self.timer = self.create_timer(
            2.0,
            self.exploration_callback
        )

        self.get_logger().info(
            'Autonomous Frontier Explorer Started'
        )

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    # ==========================================
    # MAP AND ROBOT POSITION
    # ==========================================

    def map_callback(self, msg):

        self.latest_map = msg
        self.map_version += 1

    def get_robot_pose(self):

        try:

            transform = self.tf_buffer.lookup_transform(
                'map',
                'my_amr/base_link',
                Time()
            )

            x = transform.transform.translation.x
            y = transform.transform.translation.y

            q = transform.transform.rotation

            yaw = math.atan2(
                2.0 * (q.w * q.z + q.x * q.y),
                1.0 - 2.0 * (q.y**2 + q.z**2)
            )

            return x, y, yaw

        except TransformException:

            self.get_logger().warn(
                'Waiting for robot position'
            )

            return None

    # ==========================================
    # FRONTIER DETECTION
    # ==========================================

    def world_to_grid(self, msg, x, y):
        origin = msg.info.origin
        q = origin.orientation
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y**2+q.z**2))
        dx, dy = x-origin.position.x, y-origin.position.y
        r = msg.info.resolution
        return (math.floor((math.cos(yaw)*dx+math.sin(yaw)*dy)/r),
                math.floor((-math.sin(yaw)*dx+math.cos(yaw)*dy)/r))

    def find_reachable_area(self, msg, start):
        w, h = msg.info.width, msg.info.height
        x, y = start
        if not (0 <= x < w and 0 <= y < h) or msg.data[y*w+x] != 0:
            return set()
        visited = {start}
        queue = deque([start])
        while queue:
            x, y = queue.popleft()
            for nx, ny in ((x+1,y),(x-1,y),(x,y+1),(x,y-1)):
                if (0 <= nx < w and 0 <= ny < h and
                    (nx,ny) not in visited and msg.data[ny*w+nx] == 0):
                    visited.add((nx,ny))
                    queue.append((nx,ny))
        return visited

    def detect_frontiers(self, msg, reachable=None):
        w, h = msg.info.width, msg.info.height
        cells = reachable if reachable is not None else (
            (x,y) for y in range(h) for x in range(w) if msg.data[y*w+x] == 0)
        return [(x,y) for x,y in cells if any(
            0 <= nx < w and 0 <= ny < h and msg.data[ny*w+nx] == -1
            for nx,ny in ((x+1,y),(x-1,y),(x,y+1),(x,y-1)))]

    # ==========================================
    # BFS FRONTIER CLUSTERING
    # ==========================================

    def cluster_frontiers(self, frontiers):

        remaining = set(frontiers)
        clusters = []

        while remaining:

            start = remaining.pop()
            queue = deque([start])
            cluster = [start]

            while queue:

                x, y = queue.popleft()

                neighbours = [
                    (x + 1, y),
                    (x - 1, y),
                    (x, y + 1),
                    (x, y - 1)
                ]

                for neighbour in neighbours:

                    if neighbour in remaining:

                        remaining.remove(neighbour)
                        queue.append(neighbour)
                        cluster.append(neighbour)

            clusters.append(cluster)

        return clusters

    # ==========================================
    # SAFE TARGET SELECTION
    # ==========================================

    def is_safe(self, msg, x, y):

        width = msg.info.width
        height = msg.info.height
        resolution = msg.info.resolution

        radius = math.ceil(
            self.safe_distance / resolution
        )

        for dy in range(-radius, radius + 1):

            for dx in range(-radius, radius + 1):

                if math.hypot(dx, dy) * resolution > self.safe_distance:
                    continue

                nx = x + dx
                ny = y + dy

                if not (0 <= nx < width and 0 <= ny < height):
                    return False

                if msg.data[ny * width + nx] != 0:
                    return False

        return True

    def target_clearance(self, msg, x, y, offsets):
        w, h = msg.info.width, msg.info.height
        for distance, dx, dy in offsets:
            nx, ny = x + dx, y + dy
            if not (0 <= nx < w and 0 <= ny < h) or msg.data[ny*w+nx] != 0:
                return distance
        return self.preferred_clearance

    def select_safe_targets(self, msg, clusters, reachable):
        targets = set()
        self.target_clearances = {}
        r = msg.info.resolution
        radius = math.ceil(self.search_distance / r)
        cr = math.ceil(self.preferred_clearance / r)
        offsets = sorted((math.hypot(dx, dy)*r, dx, dy)
                         for dx in range(-cr, cr+1)
                         for dy in range(-cr, cr+1)
                         if math.hypot(dx, dy)*r <= self.preferred_clearance)
        cache = {}
        for cluster in clusters:
            if len(cluster) < self.minimum_cluster_size:
                continue
            cx = sum(x for x, y in cluster)/len(cluster)
            cy = sum(y for x, y in cluster)/len(cluster)
            candidates = []
            for y in range(round(cy)-radius, round(cy)+radius+1):
                for x in range(round(cx)-radius, round(cx)+radius+1):
                    d = math.hypot(x-cx, y-cy)*r
                    if d > self.search_distance or (x,y) not in reachable:
                        continue
                    if (x,y) not in cache:
                        cache[x,y] = self.target_clearance(msg,x,y,offsets)
                    clearance = cache[x,y]
                    if clearance <= self.safe_distance or not self.is_safe(msg,x,y):
                        continue
                    score = d + 2.0*(self.preferred_clearance-clearance)
                    candidates.append((score,x,y,clearance))
            chosen = []
            for _,x,y,clearance in sorted(candidates):
                if any(math.hypot(x-a,y-b)*r <= self.retry_distance for a,b in chosen):
                    continue
                chosen.append((x,y))
                targets.add((x,y))
                self.target_clearances[x,y] = clearance
                if len(chosen) >= self.candidates_per_cluster:
                    break
        return sorted(targets)

    # ==========================================
    # GRID TO WORLD CONVERSION
    # ==========================================

    def grid_to_world(self, msg, x, y):

        resolution = msg.info.resolution
        origin = msg.info.origin

        q = origin.orientation

        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y**2 + q.z**2)
        )

        local_x = (x + 0.5) * resolution
        local_y = (y + 0.5) * resolution

        world_x = (
            origin.position.x
            + math.cos(yaw) * local_x
            - math.sin(yaw) * local_y
        )

        world_y = (
            origin.position.y
            + math.sin(yaw) * local_x
            + math.cos(yaw) * local_y
        )

        return world_x, world_y

    # ==========================================
    # FAILED AND VISITED TARGET MEMORY
    # ==========================================

    def failure_count(self, x, y):
        return sum(math.hypot(x-gx, y-gy) < self.retry_distance
                   for gx, gy in self.failure_history)

    def is_excluded(self, x, y):
        if self.failure_count(x, y) >= self.max_target_failures:
            return True


        now = self.now()

        self.failed_goals = [
            goal for goal in self.failed_goals
            if now - goal[2] < self.failed_goal_timeout
        ]

        self.visited_goals = [
            goal for goal in self.visited_goals
            if now - goal[2] < self.visited_goal_timeout
        ]

        for gx, gy, timestamp in self.failed_goals:

            if math.hypot(x - gx, y - gy) < self.retry_distance:
                return True

        for gx, gy, timestamp in self.visited_goals:

            if math.hypot(x - gx, y - gy) < self.retry_distance:
                return True

        return False

    def rank_targets(self, msg, targets, robot_pose):

        robot_x, robot_y, _ = robot_pose

        ranked = []

        for x, y in targets:

            target_x, target_y = self.grid_to_world(msg, x, y)

            distance = math.hypot(
                target_x - robot_x,
                target_y - robot_y
            )

            if distance < self.minimum_goal_distance:
                continue

            if self.is_excluded(target_x, target_y):
                continue

            ranked.append(
                (distance, target_x, target_y)
            )

        ranked.sort(key=lambda item: (item[0] + 2.0 * (self.preferred_clearance -
            self.target_clearances.get(self.world_to_grid(msg, item[1], item[2]), self.safe_distance)), item))

        return ranked

    # ==========================================
    # GOAL POSE
    # ==========================================

    def create_goal_pose(self, x, y, robot_pose):

        pose = PoseStamped()

        pose.header.frame_id = 'map'
        pose.header.stamp = self.get_clock().now().to_msg()

        pose.pose.position.x = x
        pose.pose.position.y = y

        robot_x, robot_y, _ = robot_pose

        yaw = math.atan2(
            y - robot_y,
            x - robot_x
        )

        pose.pose.orientation.z = math.sin(yaw / 2.0)
        pose.pose.orientation.w = math.cos(yaw / 2.0)

        return pose

    # ==========================================
    # MAIN EXPLORATION LOOP
    # ==========================================

    def exploration_callback(self):

        if self.state == 'SAVING_MAP':

            self.check_map_save()
            return

        if self.state in ['COMPLETED', 'PARTIAL', 'FAULT']:
            return

        if self.state == 'NAVIGATING':

            self.monitor_navigation()
            return

        if self.state == 'CANCELLING':

            elapsed = self.now() - self.cancellation_start_time

            if elapsed >= self.cancellation_timeout:

                self.enter_fault(
                    'Cancellation not confirmed'
                )

            return

        if self.state == 'PLANNING':
            if self.now() - self.planning_started >= 30.0:
                self.enter_fault('Planner response timeout')
            return

        if self.state != 'IDLE':
            return

        if self.latest_map is None:
            return

        if self.map_version < self.required_map_version:
            return

        if not self.planner_client.server_is_ready():

            self.get_logger().warn('Waiting for Nav2 planner')
            return

        if not self.navigation_client.server_is_ready():

            self.get_logger().warn('Waiting for Nav2 navigation')
            return

        robot_pose = self.get_robot_pose()

        if robot_pose is None:
            return

        if self.mission_start_time is None:

            self.mission_start_time = self.now()

        msg = self.latest_map

        reachable = self.find_reachable_area(msg, self.world_to_grid(msg, *robot_pose[:2]))
        if not reachable:
            self.get_logger().warn('BFS seed invalid; waiting for valid robot cell')
            self.completion_counter = 0
            self.completion_start_time = None
            self.blocked_since = None
            return
        all_frontiers = self.detect_frontiers(msg)
        frontiers = self.detect_frontiers(msg, reachable)
        clusters = self.cluster_frontiers(frontiers)
        targets = self.select_safe_targets(msg, clusters, reachable)
        self.get_logger().info(
            f'[BFS] Connected cells: {len(reachable)} | '
            f'All frontiers: {len(all_frontiers)} | Connected frontiers: {len(frontiers)}')

        if self.initial_frontier_count is None:

            self.initial_frontier_count = len(frontiers)

        ranked_targets = self.rank_targets(
            msg,
            targets,
            robot_pose
        )

        self.get_logger().info(
            f'Frontiers: {len(frontiers)} | '
            f'Clusters: {len(clusters)} | '
            f'Safe candidates: {len(targets)} | '
            f'Available targets: {len(ranked_targets)}'
        )

        # Check mission completion
        if self.check_completion(frontiers, targets):
            self.blocked_since = None

            self.visualize(msg, frontiers, targets)
            return

        if not ranked_targets:
            self.visualize(msg, frontiers, targets)
            # Temporary exclusions must expire before declaring exhaustion.
            retryable = []
            for gx, gy in targets:
                wx, wy = self.grid_to_world(msg, gx, gy)
                if (math.hypot(wx-robot_pose[0], wy-robot_pose[1]) >= self.minimum_goal_distance
                    and self.failure_count(wx, wy) < self.max_target_failures):
                    retryable.append((wx, wy))
            if retryable:
                self.blocked_since = None
                self.get_logger().info('[WAITING] Temporary target exclusions')
                return
            if self.blocked_since is None:
                self.blocked_since = self.now()
            if self.now() - self.blocked_since >= 10.0:
                self.partial_mission = True
                self.final_frontier_count = len(frontiers)
                self.map_name = 'autonomous_warehouse_optimized_partial_map'
                self.finish_mission()
            else:
                self.get_logger().warn('[EXHAUSTED] No retryable targets; checking stability')
            return

        self.blocked_since = None
        distance, x, y = ranked_targets[0]

        self.selected_goal = (x, y)

        pose = self.create_goal_pose(x, y, robot_pose)

        self.get_logger().info(
            f'Selected target: ({x:.2f}, {y:.2f}) | '
            f'Distance: {distance:.2f} m'
        )

        self.visualize(msg, frontiers, targets)

        self.validate_path(pose)

    # ==========================================
    # NEW: COMPLETION DETECTION
    # ==========================================

    def check_completion(self, frontiers, targets):

        conditions_met = (
            len(frontiers) <= self.maximum_remaining_frontiers
            and len(targets) == 0
            and self.navigation_goal_handle is None
            and self.selected_goal is None
            and self.state == 'IDLE'
        )

        if not conditions_met:

            self.completion_counter = 0
            self.completion_start_time = None

            return False

        # Do not count the same map twice
        if self.map_version == self.last_checked_map_version:
            return True

        self.last_checked_map_version = self.map_version

        if self.completion_start_time is None:

            self.completion_start_time = self.now()

        self.completion_counter += 1

        elapsed = self.now() - self.completion_start_time

        self.get_logger().info(
            f'[COMPLETION] Confirmation '
            f'{self.completion_counter}/'
            f'{self.required_confirmations} | '
            f'Stable for {elapsed:.1f}s'
        )

        if (
            self.completion_counter >= self.required_confirmations
            and elapsed >= self.minimum_confirmation_duration
        ):

            self.final_frontier_count = len(frontiers)

            self.finish_mission()

        return True

    # ==========================================
    # NEW: MISSION COMPLETION
    # ==========================================

    def finish_mission(self):

        self.state = 'SAVING_MAP'

        self.get_logger().info(
            '======================================'
        )

        self.get_logger().info(
            '[PARTIAL] Candidate search exhausted; coverage not verified'
            if self.partial_mission else '[MISSION COMPLETE] Exploration criteria satisfied'
        )

        self.print_statistics()

        self.save_map()

    # ==========================================
    # NEW: MISSION STATISTICS
    # ==========================================

    def print_statistics(self):

        duration = self.now() - self.mission_start_time

        minutes = int(duration // 60)
        seconds = duration % 60

        reduction = 0.0

        if self.initial_frontier_count > 0:

            reduction = (
                1.0
                - self.final_frontier_count
                / self.initial_frontier_count
            ) * 100.0

        self.get_logger().info(
            f'[STATISTICS] Successful goals: '
            f'{self.successful_goals}'
        )

        self.get_logger().info(
            f'[STATISTICS] Failed target attempts: '
            f'{self.failed_goal_count}'
        )

        self.get_logger().info(
            f'[STATISTICS] Automatic watchdog recoveries: '
            f'{self.automatic_recoveries}'
        )

        self.get_logger().info(
            f'[STATISTICS] Exploration time: '
            f'{minutes} min {seconds:.1f} sec'
        )

        self.get_logger().info(
            f'[STATISTICS] Initial frontiers: '
            f'{self.initial_frontier_count}'
        )

        self.get_logger().info(
            f'[STATISTICS] Remaining frontiers: '
            f'{self.final_frontier_count}'
        )

        self.get_logger().info(
            f'[STATISTICS] Frontier reduction: '
            f'{reduction:.2f}%'
        )

        self.get_logger().info(
            '======================================'
        )

    # ==========================================
    # NEW: AUTOMATIC MAP SAVING
    # ==========================================

    def save_map(self):

        try:

            self.map_directory.mkdir(
                parents=True,
                exist_ok=True
            )

            map_path = self.map_directory / self.map_name

            command = [
                'ros2',
                'run',
                'nav2_map_server',
                'map_saver_cli',
                '-f',
                str(map_path),
                '--ros-args',
                '-p',
                'use_sim_time:=true',
                '-p',
                'save_map_timeout:=10.0'
            ]

            self.get_logger().info(
                '[MAP SAVER] Saving final warehouse map'
            )

            self.map_save_process = subprocess.Popen(
                command
            )

        except Exception as error:

            self.enter_fault(
                f'Map saving could not start: {error}'
            )

    def check_map_save(self):

        if self.map_save_process is None:

            self.enter_fault('Map saver process missing')
            return

        return_code = self.map_save_process.poll()

        if return_code is None:
            return

        self.map_save_process = None

        if return_code == 0:

            pgm_file = self.map_directory / (
                self.map_name + '.pgm'
            )

            yaml_file = self.map_directory / (
                self.map_name + '.yaml'
            )

            if not pgm_file.exists() or not yaml_file.exists():

                self.enter_fault(
                    'Expected map files were not found'
                )

                return

            self.state = 'PARTIAL' if self.partial_mission else 'COMPLETED'

            self.get_logger().info(
                '[MAP SAVER] Map saved successfully'
            )

            self.get_logger().info(
                f'[MAP SAVER] {pgm_file}'
            )

            self.get_logger().info(
                f'[MAP SAVER] {yaml_file}'
            )

            self.get_logger().info(
                ('[PARTIAL] ' if self.partial_mission else '[COMPLETED] ') +
                'Autonomous exploration stopped. '
                'No further navigation goals will be sent.'
            )

        else:

            self.enter_fault(
                f'Map saving failed with code {return_code}'
            )

    # ==========================================
    # PATH VALIDATION
    # ==========================================

    def validate_path(self, pose):

        self.state = 'PLANNING'
        self.planning_started = self.now()

        goal = ComputePathToPose.Goal()

        goal.goal = pose
        goal.planner_id = 'GridBased'
        goal.use_start = False

        self.get_logger().info(
            '[PLANNING] Checking path availability'
        )

        future = self.planner_client.send_goal_async(goal)

        future.add_done_callback(
            lambda result: self.planner_response(result, pose)
        )

    def planner_response(self, future, pose):
        if self.state != 'PLANNING':
            return

        try:

            goal_handle = future.result()

            if not goal_handle.accepted:

                self.handle_failed_goal(
                    'Planner rejected target'
                )

                return

            result_future = goal_handle.get_result_async()

            result_future.add_done_callback(
                lambda result: self.planner_result(result, pose)
            )

        except Exception as error:

            self.enter_fault(
                f'Planner communication error: {error}'
            )

    def planner_result(self, future, pose):
        if self.state != 'PLANNING':
            return

        try:

            response = future.result()

            if response.status != GoalStatus.STATUS_SUCCEEDED:

                self.handle_failed_goal(
                    'No valid navigation path'
                )

                return

            path = response.result.path

            if not path.poses:

                self.handle_failed_goal(
                    'Planner returned an empty path'
                )

                return

            self.get_logger().info(
                f'[PLANNING] Valid path found: '
                f'{len(path.poses)} poses'
            )

            end = path.poses[-1].pose.position
            error = math.hypot(end.x-pose.pose.position.x, end.y-pose.pose.position.y)
            if path.header.frame_id != pose.header.frame_id or not math.isfinite(error) or error > 0.15:
                self.handle_failed_goal('Path endpoint or frame invalid')
                return
            self.send_navigation_goal(pose)

        except Exception as error:

            self.enter_fault(
                f'Path result error: {error}'
            )

    # ==========================================
    # NAVIGATION
    # ==========================================

    def send_navigation_goal(self, pose):

        self.state = 'NAVIGATING'

        self.navigation_start_time = self.now()
        self.last_progress_time = self.now()
        self.last_progress_pose = self.get_robot_pose()

        goal = NavigateToPose.Goal()
        goal.pose = pose

        self.get_logger().info(
            '[NAVIGATING] Sending exploration goal'
        )

        self.feedback_distance = None
        self.best_feedback_distance = None
        self.feedback_recoveries = 0
        self.last_recovery_time = None
        future = self.navigation_client.send_goal_async(
            goal, feedback_callback=self.navigation_feedback)

        future.add_done_callback(
            self.navigation_response
        )

    def navigation_response(self, future):

        try:

            goal_handle = future.result()

            if not goal_handle.accepted:

                if self.state != 'FAULT':

                    self.handle_failed_goal(
                        'Navigation goal rejected'
                    )

                return

            self.navigation_goal_handle = goal_handle

            self.navigation_start_time = self.now()
            self.last_progress_time = self.now()
            self.last_progress_pose = self.get_robot_pose()

            self.get_logger().info(
                '[NAVIGATING] Goal accepted'
            )

            result_future = goal_handle.get_result_async()

            result_future.add_done_callback(
                self.navigation_result
            )

            if self.state == 'FAULT':

                goal_handle.cancel_goal_async()

        except Exception as error:

            self.enter_fault(
                f'Navigation communication error: {error}'
            )

    # ==========================================
    # NAVIGATION WATCHDOG
    # ==========================================

    def navigation_feedback(self, message):
        if self.state != 'NAVIGATING':
            return
        feedback = message.feedback
        distance = float(feedback.distance_remaining)
        if math.isfinite(distance) and distance > 0.0:
            self.feedback_distance = distance
            if self.best_feedback_distance is None:
                self.best_feedback_distance = distance
            elif self.best_feedback_distance - distance >= self.minimum_progress:
                self.best_feedback_distance = distance
                self.last_progress_time = self.now()
        if feedback.number_of_recoveries > self.feedback_recoveries:
            self.feedback_recoveries = feedback.number_of_recoveries
            self.last_recovery_time = self.now()
            self.get_logger().info(f'[NAV2 RECOVERY] Count: {self.feedback_recoveries}')

    def monitor_navigation(self):

        now = self.now()

        if self.navigation_goal_handle is None:

            if now - self.navigation_start_time >= self.stuck_timeout:

                self.enter_fault(
                    'Navigation goal acceptance not confirmed'
                )

            return

        elapsed = now - self.navigation_start_time

        if elapsed >= self.maximum_navigation_time:

            self.cancel_navigation(
                'Maximum navigation duration exceeded'
            )

            return

        robot_pose = self.get_robot_pose()

        if robot_pose is not None:

            if self.last_progress_pose is None:

                self.last_progress_pose = robot_pose
                self.last_progress_time = now

            else:

                x, y, yaw = robot_pose
                old_x, old_y, old_yaw = self.last_progress_pose

                movement = math.hypot(
                    x - old_x,
                    y - old_y
                )

                rotation = abs(
                    math.atan2(
                        math.sin(yaw - old_yaw),
                        math.cos(yaw - old_yaw)
                    )
                )

                if (
                    movement >= self.minimum_progress
                    or (rotation >= self.minimum_rotation and
                        (self.feedback_distance is None or self.feedback_distance <= 0.20))
                ):

                    self.last_progress_pose = robot_pose
                    self.last_progress_time = now

        no_progress_time = now - self.last_progress_time

        self.get_logger().info(
            f'[WATCHDOG] Navigation: {elapsed:.1f}s | '
            f'No progress: {no_progress_time:.1f}s | '
            f'Remaining: {self.feedback_distance} | Recoveries: {self.feedback_recoveries}'
        )

        if no_progress_time >= self.stuck_timeout:
            if (self.last_recovery_time is not None and
                    now - self.last_recovery_time < self.recovery_grace):
                return

            self.cancel_navigation(
                'Robot stuck: insufficient movement'
            )

    # ==========================================
    # CANCEL ACTIVE NAVIGATION
    # ==========================================

    def cancel_navigation(self, reason):

        if self.state != 'NAVIGATING':
            return

        if self.navigation_goal_handle is None:

            self.enter_fault(
                'Cannot cancel: missing goal handle'
            )

            return

        self.state = 'CANCELLING'
        self.cancellation_start_time = self.now()

        self.get_logger().warn(
            f'[STUCK] {reason}'
        )

        self.get_logger().warn(
            '[CANCELLING] Cancelling current navigation goal'
        )

        future = self.navigation_goal_handle.cancel_goal_async()

        future.add_done_callback(
            self.cancel_response
        )

    def cancel_response(self, future):

        if self.state != 'CANCELLING':
            return

        try:

            response = future.result()

            if response.goals_canceling:

                self.get_logger().info(
                    '[CANCELLING] Cancellation accepted. '
                    'Waiting for final result.'
                )

            else:

                self.get_logger().warn(
                    '[CANCELLING] Cancellation not accepted. '
                    'Waiting for final result.'
                )

        except Exception as error:

            self.enter_fault(
                f'Cancellation communication error: {error}'
            )

    # ==========================================
    # NAVIGATION RESULT
    # ==========================================

    def navigation_result(self, future):

        try:

            response = future.result()
            status = response.status

            was_fault = self.state == 'FAULT'
            was_cancelling = self.state == 'CANCELLING'

            self.navigation_goal_handle = None

            if was_fault:

                self.get_logger().warn(
                    f'[FAULT] Final navigation status: {status}'
                )

                return

            if status == GoalStatus.STATUS_SUCCEEDED:

                self.successful_goals += 1

                self.get_logger().info(
                    '[SUCCESS] Exploration target reached'
                )

                if self.selected_goal is not None:

                    x, y = self.selected_goal

                    self.visited_goals.append(
                        (x, y, self.now())
                    )

                self.selected_goal = None
                self.required_map_version = self.map_version + 1

                self.state = 'IDLE'

            elif status == GoalStatus.STATUS_CANCELED:

                if was_cancelling:

                    self.automatic_recoveries += 1

                self.handle_failed_goal(
                    'Navigation cancelled successfully'
                )

            elif status == GoalStatus.STATUS_ABORTED:

                if was_cancelling:

                    self.automatic_recoveries += 1

                self.handle_failed_goal(
                    'Navigation aborted by Nav2'
                )

            else:

                self.enter_fault(
                    f'Unexpected navigation status: {status}'
                )

        except Exception as error:

            self.enter_fault(
                f'Navigation result error: {error}'
            )

    # ==========================================
    # FAILURE RECOVERY
    # ==========================================

    def handle_failed_goal(self, reason):

        self.failed_goal_count += 1

        self.get_logger().warn(
            f'[RECOVERY] {reason}'
        )

        if self.selected_goal is not None:

            x, y = self.selected_goal

            self.failure_history.append((x, y))
            self.failed_goals.append(
                (x, y, self.now())
            )

            self.get_logger().warn(
                f'[BLACKLIST] Target ({x:.2f}, {y:.2f}) '
                f'excluded for {self.failed_goal_timeout:.0f}s'
            )

        self.selected_goal = None
        self.navigation_goal_handle = None
        self.last_progress_pose = None

        self.state = 'IDLE'

    def enter_fault(self, reason):

        self.state = 'FAULT'

        self.get_logger().error(
            f'[FAULT] {reason}. No new goals will be sent.'
        )

    # ==========================================
    # RVIZ VISUALIZATION
    # ==========================================

    def visualize(self, msg, frontiers, targets):

        marker = Marker()

        marker.header = msg.header
        marker.ns = 'frontiers'
        marker.id = 0

        marker.type = Marker.POINTS
        marker.action = Marker.ADD

        marker.pose.orientation.w = 1.0

        marker.scale.x = 0.15
        marker.scale.y = 0.15

        marker.color.a = 1.0

        groups = [
            (frontiers, (1.0, 0.0, 0.0)),
            (targets, (0.0, 1.0, 0.0))
        ]

        for cells, rgb in groups:

            for x, y in cells:

                wx, wy = self.grid_to_world(msg, x, y)

                point = Point()

                point.x = wx
                point.y = wy
                point.z = 0.05

                marker.points.append(point)

                color = ColorRGBA()

                color.r = rgb[0]
                color.g = rgb[1]
                color.b = rgb[2]
                color.a = 1.0

                marker.colors.append(color)

        if not marker.points:

            marker.action = Marker.DELETE

        self.marker_publisher.publish(marker)

        goal_marker = Marker()

        goal_marker.header = msg.header
        goal_marker.ns = 'selected_target'
        goal_marker.id = 1

        goal_marker.type = Marker.SPHERE
        goal_marker.pose.orientation.w = 1.0

        if self.selected_goal is not None:

            x, y = self.selected_goal

            goal_marker.action = Marker.ADD

            goal_marker.pose.position.x = x
            goal_marker.pose.position.y = y
            goal_marker.pose.position.z = 0.15

            goal_marker.scale.x = 0.30
            goal_marker.scale.y = 0.30
            goal_marker.scale.z = 0.30

            goal_marker.color.b = 1.0
            goal_marker.color.a = 1.0

        else:

            goal_marker.action = Marker.DELETE

        self.marker_publisher.publish(goal_marker)


def main(args=None):

    rclpy.init(args=args)

    node = FrontierExplorer()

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