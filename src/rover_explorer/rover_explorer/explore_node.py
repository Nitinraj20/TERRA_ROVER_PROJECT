#!/usr/bin/env python3
import random
import math
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSDurabilityPolicy, QoSHistoryPolicy
from rclpy.time import Time
from rclpy.duration import Duration
import tf2_ros
from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose, ComputePathToPose
from lifecycle_msgs.srv import GetState
from lifecycle_msgs.msg import State
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
import os
class RandomExplorer(Node):
    def __init__(self):
        super().__init__('random_explorer')
        self.declare_parameter('occupied_thresh', 50)
        self.declare_parameter('robot_clearance_m', 0.45)
        self.declare_parameter('max_goals', 0)
        self.declare_parameter('max_sample_attempts', 200)
        self.declare_parameter('goal_retry_delay_sec', 2.0)
        self.declare_parameter('min_goal_distance_m', 1.5)
        self.declare_parameter('max_goal_distance_m', 2.5)
        self.declare_parameter('max_goal_distance_expand_step', 1.5)
        self.declare_parameter('max_goal_distance_cap', 4.0)
        self.occupied_thresh = self.get_parameter('occupied_thresh').value
        self.robot_clearance_m = self.get_parameter('robot_clearance_m').value
        self.max_goals = self.get_parameter('max_goals').value
        self.max_sample_attempts = self.get_parameter('max_sample_attempts').value
        self.goal_retry_delay_sec = self.get_parameter('goal_retry_delay_sec').value
        self.min_goal_distance_m = self.get_parameter('min_goal_distance_m').value
        self.max_goal_distance_m = self.get_parameter('max_goal_distance_m').value
        self.max_goal_distance_expand_step = self.get_parameter('max_goal_distance_expand_step').value
        self.max_goal_distance_cap = self.get_parameter('max_goal_distance_cap').value
        self.map_data = None
        self.goals_sent = 0
        self._last_goal_send_time = None
        self.declare_parameter('min_seconds_between_goals', 1.0)
        self.min_seconds_between_goals = self.get_parameter('min_seconds_between_goals').value
        self.declare_parameter('goal_timeout_sec', 60.0)
        self.goal_timeout_sec = self.get_parameter('goal_timeout_sec').value
        self._goal_timeout_timer = None
        self._current_goal_handle = None
        self.declare_parameter('failure_blacklist_radius_m', 2.5)
        self.declare_parameter('failure_blacklist_max_entries', 20)
        self.failure_blacklist_radius_m = self.get_parameter('failure_blacklist_radius_m').value
        self.failure_blacklist_max_entries = self.get_parameter('failure_blacklist_max_entries').value
        self._failure_locations = []
        self._last_goal_xy = None
        self.declare_parameter('camera_topic', '/camera/image_raw')
        self.declare_parameter('image_output_dir', '/data/sor_ws/src/ros2_rover/src/rover_explorer/captured_images')
        self.camera_topic = self.get_parameter('camera_topic').value
        self.image_output_dir = self.get_parameter('image_output_dir').value
        os.makedirs(self.image_output_dir, exist_ok=True)
        self.bridge = CvBridge()
        self.latest_frame = None
        self.image_count = 0
        camera_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            durability=QoSDurabilityPolicy.VOLATILE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.create_subscription(Image, self.camera_topic, self._camera_callback, camera_qos)
        map_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.map_sub = self.create_subscription(
            OccupancyGrid, '/map', self.map_callback, map_qos)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self._action_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self._compute_path_client = ActionClient(self, ComputePathToPose, 'compute_path_to_pose')
        self._lifecycle_clients = {
            name: self.create_client(GetState, f'/{name}/get_state')
            for name in ('controller_server', 'planner_server', 'bt_navigator')
        }
        self._lifecycle_check_timer = None
        self.get_logger().info('Waiting for map...')
        self._retry_timer = self.create_timer(1.0, self._startup_check)
    def _startup_check(self):
        if self.map_data is None:
            self.get_logger().info('Still waiting for /map...')
            return
        self._retry_timer.cancel()
        self.get_logger().info('Map received. Waiting for Nav2 action server...')
        self._action_client.wait_for_server()
        self.get_logger().info('Nav2 action server ready. Waiting for Nav2 lifecycle nodes to activate...')
        self._lifecycle_check_timer = self.create_timer(1.0, self._check_lifecycle_active)
    def _check_lifecycle_active(self):
        pending = []
        for name, client in self._lifecycle_clients.items():
            if not client.service_is_ready():
                pending.append(name)
                continue
            req = GetState.Request()
            future = client.call_async(req)
            future.add_done_callback(
                lambda f, name=name: self._on_lifecycle_state(name, f))
        if not hasattr(self, '_lifecycle_states'):
            self._lifecycle_states = {}
        if pending:
            self.get_logger().info(
                f'Waiting for lifecycle services to become available: {pending}')
    def _on_lifecycle_state(self, name, future):
        try:
            result = future.result()
        except Exception as e:
            self.get_logger().warn(f'Lifecycle state check for {name} failed: {e}')
            return
        self._lifecycle_states[name] = result.current_state.id
        not_active = [
            n for n in self._lifecycle_clients
            if self._lifecycle_states.get(n) != State.PRIMARY_STATE_ACTIVE
        ]
        if not_active:
            self.get_logger().info(f'Waiting for nodes to become active: {not_active}')
            return
        self._lifecycle_check_timer.cancel()
        self.get_logger().info('All Nav2 lifecycle nodes active. Starting exploration.')
        self.send_next_goal()
    def map_callback(self, msg):
        self.map_data = msg
    def get_robot_pose(self):
        try:
            trans = self.tf_buffer.lookup_transform(
                'map', 'base_link', Time(), timeout=Duration(seconds=0.5))
            return trans.transform.translation.x, trans.transform.translation.y
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException,
                tf2_ros.ExtrapolationException) as e:
            self.get_logger().warn(f'TF lookup failed: {e}')
            return None
    def index_to_world(self, row, col):
        info = self.map_data.info
        x = info.origin.position.x + (col + 0.5) * info.resolution
        y = info.origin.position.y + (row + 0.5) * info.resolution
        return x, y
    def world_to_index(self, x, y):
        info = self.map_data.info
        col = int((x - info.origin.position.x) / info.resolution)
        row = int((y - info.origin.position.y) / info.resolution)
        return row, col
    def cell_value(self, row, col):
        info = self.map_data.info
        if row < 0 or row >= info.height or col < 0 or col >= info.width:
            return -1
        idx = row * info.width + col
        return self.map_data.data[idx]
    def is_free(self, row, col):
        val = self.cell_value(row, col)
        return 0 <= val < self.occupied_thresh
    def is_not_occupied(self, row, col):
        val = self.cell_value(row, col)
        return val < self.occupied_thresh
    def has_clearance(self, row, col):
        info = self.map_data.info
        clearance_cells = max(1, int(self.robot_clearance_m / info.resolution))
        for dr in range(-clearance_cells, clearance_cells + 1):
            for dc in range(-clearance_cells, clearance_cells + 1):
                if not self.is_not_occupied(row + dr, col + dc):
                    return False
        return True
    def sample_random_goal_near(self, robot_x, robot_y, min_dist, max_dist):
        if self.map_data is None:
            return None
        for _ in range(self.max_sample_attempts):
            angle = random.uniform(0, 2 * math.pi)
            dist = random.uniform(min_dist, max_dist)
            x = robot_x + dist * math.cos(angle)
            y = robot_y + dist * math.sin(angle)
            row, col = self.world_to_index(x, y)
            if self.is_free(row, col) and self.has_clearance(row, col) and not self._is_blacklisted(x, y):
                return x, y
        return None
    def sample_random_goal(self):
        robot_pose = self.get_robot_pose()
        if robot_pose is None:
            self.get_logger().warn('Could not get robot pose from TF. Skipping this round.')
            return None
        robot_x, robot_y = robot_pose
        max_dist = self.max_goal_distance_m
        while max_dist <= self.max_goal_distance_cap:
            result = self.sample_random_goal_near(
                robot_x, robot_y, self.min_goal_distance_m, max_dist)
            if result is not None:
                goal_x, goal_y = result
                return goal_x, goal_y, robot_x, robot_y
            self.get_logger().info(
                f'No valid goal within {max_dist:.1f} m. Expanding search radius...')
            max_dist += self.max_goal_distance_expand_step
            if max_dist > self.max_goal_distance_cap:
                self.get_logger().warn(
                    f'Exceeded max_goal_distance_cap={self.max_goal_distance_cap:.1f} m. '
                    f'No reachable frontier found this cycle.')
                return None
        return None
    def build_goal_pose(self, x, y, robot_x, robot_y):
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.position.z = 0.0
        dx = x - robot_x
        dy = y - robot_y
        yaw = math.atan2(dy, dx)
        pose.pose.orientation.z = math.sin(yaw / 2.0)
        pose.pose.orientation.w = math.cos(yaw / 2.0)
        return pose
    def send_next_goal(self):
        if self.max_goals > 0 and self.goals_sent >= self.max_goals:
            self.get_logger().info(f'Reached max_goals={self.max_goals}. Stopping exploration.')
            return
        now = self.get_clock().now()
        if self._last_goal_send_time is not None:
            elapsed = (now - self._last_goal_send_time).nanoseconds / 1e9
            if elapsed < self.min_seconds_between_goals:
                wait_time = self.min_seconds_between_goals - elapsed
                if self._retry_timer is not None:
                    self._retry_timer.cancel()
                self._retry_timer = self.create_timer(wait_time, self._retry_once)
                return
        result = self.sample_random_goal()
        if result is None:
            self.get_logger().warn(
                'Could not find a valid free-space goal nearby. Retrying shortly...')
            if self._retry_timer is not None:
                self._retry_timer.cancel()
            self._retry_timer = self.create_timer(self.goal_retry_delay_sec, self._retry_once)
            return
        x, y, robot_x, robot_y = result
        goal_pose = self.build_goal_pose(x, y, robot_x, robot_y)
        self._validate_and_send_goal(goal_pose, x, y, robot_x, robot_y)

    def _validate_and_send_goal(self, goal_pose, x, y, robot_x, robot_y):
        if not self._compute_path_client.server_is_ready():
            self.get_logger().warn('compute_path_to_pose not ready; sending goal without validation.')
            self._send_nav_goal(goal_pose, x, y)
            return
        start_pose = PoseStamped()
        start_pose.header.frame_id = 'map'
        start_pose.header.stamp = self.get_clock().now().to_msg()
        start_pose.pose.position.x = robot_x
        start_pose.pose.position.y = robot_y
        start_pose.pose.orientation.w = 1.0
        req = ComputePathToPose.Goal()
        req.goal = goal_pose
        req.start = start_pose
        req.use_start = True
        send_future = self._compute_path_client.send_goal_async(req)
        send_future.add_done_callback(
            lambda f: self._on_path_check_response(f, goal_pose, x, y))

    def _on_path_check_response(self, future, goal_pose, x, y):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().warn(f'Path check rejected for ({x:.2f},{y:.2f}). Resampling.')
            self._blacklist_and_retry(x, y)
            return
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(
            lambda f: self._on_path_check_result(f, goal_pose, x, y))

    def _on_path_check_result(self, future, goal_pose, x, y):
        try:
            path = future.result().result.path
        except Exception as e:
            self.get_logger().warn(f'Path check failed for ({x:.2f},{y:.2f}): {e}. Resampling.')
            self._blacklist_and_retry(x, y)
            return
        if len(path.poses) == 0:
            self.get_logger().warn(f'No valid path to ({x:.2f},{y:.2f}). Resampling.')
            self._blacklist_and_retry(x, y)
            return
        self._send_nav_goal(goal_pose, x, y)

    def _blacklist_and_retry(self, x, y):
        self._failure_locations.append((x, y))
        if len(self._failure_locations) > self.failure_blacklist_max_entries:
            self._failure_locations.pop(0)
        if self._retry_timer is not None:
            self._retry_timer.cancel()
        self._retry_timer = self.create_timer(self.goal_retry_delay_sec, self._retry_once)

    def _send_nav_goal(self, goal_pose, x, y):
        self.goals_sent += 1
        self.get_logger().info(
            f'[Goal {self.goals_sent}] Sending goal -> x={x:.2f}, y={y:.2f}')
        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = goal_pose
        self._last_goal_send_time = self.get_clock().now()
        self._last_goal_xy = (x, y)
        send_future = self._action_client.send_goal_async(goal_msg)
        send_future.add_done_callback(self._goal_response_callback)
    def _retry_once(self):
        if self._retry_timer is not None:
            self._retry_timer.cancel()
            self._retry_timer = None
        self.send_next_goal()
    def _camera_callback(self, msg):
        try:
            self.latest_frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().warn(f'Failed to convert camera image: {e}')
    def _save_current_frame(self):
        if self.latest_frame is None:
            self.get_logger().warn('No camera frame available yet; skipping image capture.')
            return
        self.image_count += 1
        filename = os.path.join(self.image_output_dir, f'image_{self.image_count:03d}.png')
        cv2.imwrite(filename, self.latest_frame)
        self.get_logger().info(f'Saved image: {filename}')
    def _goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().warn('Goal rejected by Nav2. Retrying after a short delay.')
            if self._retry_timer is not None:
                self._retry_timer.cancel()
            self._retry_timer = self.create_timer(self.goal_retry_delay_sec, self._retry_once)
            return
        self._current_goal_handle = goal_handle
        if self._goal_timeout_timer is not None:
            self._goal_timeout_timer.cancel()
        self._goal_timeout_timer = self.create_timer(self.goal_timeout_sec, self._on_goal_timeout)
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._result_callback)
    def _on_goal_timeout(self):
        if self._goal_timeout_timer is not None:
            self._goal_timeout_timer.cancel()
            self._goal_timeout_timer = None
        if self._current_goal_handle is not None:
            self.get_logger().warn(
                f'Goal timed out after {self.goal_timeout_sec:.0f}s. Canceling and moving on.')
            self._current_goal_handle.cancel_goal_async()
    def _result_callback(self, future):
        if self._goal_timeout_timer is not None:
            self._goal_timeout_timer.cancel()
            self._goal_timeout_timer = None
        self._current_goal_handle = None
        status = future.result().status
        if status == 4:
            self.get_logger().info('Goal succeeded!')
            self._save_current_frame()
        elif status == 6:
            self.get_logger().warn('Goal aborted.')
            self._record_failure()
        elif status == 5:
            self.get_logger().warn('Goal canceled.')
            self._record_failure()
        else:
            self.get_logger().warn(f'Goal finished with status: {status}')
            self._record_failure()
        self.send_next_goal()
    def _record_failure(self):
        if self._last_goal_xy is not None:
            self._failure_locations.append(self._last_goal_xy)
            if len(self._failure_locations) > self.failure_blacklist_max_entries:
                self._failure_locations.pop(0)
    def _is_blacklisted(self, x, y):
        for (bx, by) in self._failure_locations:
            if math.hypot(x - bx, y - by) < self.failure_blacklist_radius_m:
                return True
        return False
def main(args=None):
    rclpy.init(args=args)
    node = RandomExplorer()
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
