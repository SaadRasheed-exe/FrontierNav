"""Path generator node for frontier-based exploration.

The node subscribes to frontier centroid poses and the occupancy grid map,
selects the closest reachable frontier centroid to the robot, plans a path
to it with A*, and publishes the resulting path. If planning fails for the
closest centroid, it falls back to the next closest centroid and keeps
trying until a path is found or the candidate list is exhausted.

Once a path has been published, the node keeps tracking the robot's
progress toward the selected goal so that it knows when to select and
publish a path to a new frontier.
"""

import math

import numpy as np

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Pose, PoseArray, PoseStamped
from nav_msgs.msg import OccupancyGrid, Path

import tf2_ros

from robot_behaviours.utils.coordinate_transforms import (
    CoordinateTransform,
    MapMetadata,
)
from robot_behaviours.utils.path_planner import AStarPlanner
from robot_behaviours.utils.pure_pursuit import PathFollowingState
from robot_behaviours.utils.tf_manager import TransformManager


class PathGeneratorNode(Node):
    """Select the closest reachable frontier centroid and publish a path to it."""

    def __init__(self):
        super().__init__('path_generator')

        robot_radius = 0.5
        map_res = 0.05
        inflation_radius = int(math.ceil(robot_radius / map_res))

        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('robot_frame', 'base_link')
        self.declare_parameter('centroid_topic', '/frontier_centroids_pose')
        self.declare_parameter('map_topic', '/map')
        self.declare_parameter('path_topic', '/exploration_path')
        self.declare_parameter('planning_frequency', 20.0)
        self.declare_parameter('goal_tolerance', 0.15)
        self.declare_parameter('obstacle_threshold', 50)
        self.declare_parameter('obstacle_inflation_radius', inflation_radius)

        self.map_frame = self.get_parameter('map_frame').value
        self.robot_frame = self.get_parameter('robot_frame').value
        self.centroid_topic = self.get_parameter('centroid_topic').value
        self.map_topic = self.get_parameter('map_topic').value
        self.path_topic = self.get_parameter('path_topic').value
        self.planning_frequency = self.get_parameter('planning_frequency').value
        self.goal_tolerance = self.get_parameter('goal_tolerance').value
        self.obstacle_threshold = self.get_parameter('obstacle_threshold').value
        self.obstacle_inflation_radius = (
            self.get_parameter('obstacle_inflation_radius').value
        )

        self.frontier_centroids = []
        self.map_msg = None
        self.current_path = None
        self.current_goal = None

        self.planner = AStarPlanner(
            obstacle_threshold=self.obstacle_threshold,
            obstacle_inflation_radius=self.obstacle_inflation_radius,
        )
        # Used only to detect when the robot has reached the currently
        # selected goal, so a new frontier can be chosen.
        self.path_state = PathFollowingState(goal_tolerance=self.goal_tolerance)

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.tf_manager = TransformManager(self.tf_buffer, self.get_logger())

        self.centroid_sub = self.create_subscription(
            PoseArray,
            self.centroid_topic,
            self.centroid_callback,
            10,
        )
        self.map_sub = self.create_subscription(
            OccupancyGrid,
            self.map_topic,
            self.map_callback,
            10,
        )

        self.path_pub = self.create_publisher(
            Path,
            self.path_topic,
            10,
        )

        self.timer = self.create_timer(1.0 / self.planning_frequency, self.planning_loop)

        self.get_logger().info('Path generator started.')

    def centroid_callback(self, msg: PoseArray) -> None:
        """Cache the latest frontier centroid poses."""
        self.frontier_centroids = [
            (pose.position.x, pose.position.y)
            for pose in msg.poses
        ]

    def map_callback(self, msg: OccupancyGrid) -> None:
        """Cache the latest occupancy grid."""
        self.map_msg = msg

    def get_robot_pose(self):
        """Return the robot pose in the map frame as (x, y, yaw)."""
        return self.tf_manager.get_pose_2d(self.map_frame, self.robot_frame)

    @staticmethod
    def calculate_distance(robot_position, centroid):
        """Calculate Euclidean distance between two world positions."""
        robot_x, robot_y = robot_position
        centroid_x, centroid_y = centroid

        dx = centroid_x - robot_x
        dy = centroid_y - robot_y

        return math.sqrt(dx * dx + dy * dy)

    def sort_centroids_by_distance(self, robot_position):
        """Return frontier centroids ordered from closest to farthest."""
        return sorted(
            self.frontier_centroids,
            key=lambda centroid: self.calculate_distance(robot_position, centroid),
        )

    def get_coordinate_transform(self):
        """Build a coordinate transform from the latest map message."""
        if self.map_msg is None:
            return None

        metadata = MapMetadata.from_occupancy_grid(self.map_msg)
        return CoordinateTransform(metadata)

    def plan_to_centroid(self, robot_position, centroid):
        """Plan an A* path from the robot to a centroid."""
        if self.map_msg is None:
            self.get_logger().warn(
                'No map received yet.',
                throttle_duration_sec=5.0,
            )
            return None

        transform = self.get_coordinate_transform()
        if transform is None:
            return None

        robot_x, robot_y = robot_position
        centroid_x, centroid_y = centroid

        start = transform.world_to_grid(robot_x, robot_y)
        goal = transform.world_to_grid(centroid_x, centroid_y)

        data = np.asarray(self.map_msg.data, dtype=np.int8)
        grid = data.reshape((self.map_msg.info.height, self.map_msg.info.width))

        try:
            path_cells = self.planner.plan(grid, start, goal, debug=True, logger=self.get_logger())
        except ValueError as exc:
            self.get_logger().warn(
                f'Path planning failed for centroid ({centroid_x:.2f}, {centroid_y:.2f}): {exc}'
            )
            return None

        return [transform.grid_to_world(x, y) for x, y in path_cells]

    def choose_path(self, robot_position):
        """Pick the first centroid that yields a valid path."""
        if not self.frontier_centroids:
            return None, None

        for index, centroid in enumerate(self.sort_centroids_by_distance(robot_position)):
            distance = self.calculate_distance(robot_position, centroid)
            self.get_logger().info(
                f'Trying centroid #{index + 1}: ({centroid[0]:.2f}, {centroid[1]:.2f}) '
                f'distance {distance:.2f} m'
            )

            path = self.plan_to_centroid(robot_position, centroid)
            if path is None:
                continue

            return centroid, path

        return None, None

    def publish_path(self, path_points):
        """Publish the selected path as a nav_msgs/Path message."""
        msg = Path()
        msg.header.frame_id = self.map_frame
        msg.header.stamp = self.get_clock().now().to_msg()

        for x, y in path_points:
            pose = Pose()
            pose.position.x = x
            pose.position.y = y
            pose.position.z = 0.0
            pose.orientation.w = 1.0

            pose_stamped = PoseStamped()
            pose_stamped.header.frame_id = self.map_frame
            pose_stamped.header.stamp = msg.header.stamp
            pose_stamped.pose = pose
            msg.poses.append(pose_stamped)

        self.path_pub.publish(msg)

    def planning_loop(self):
        """Select a reachable frontier centroid and publish a path to it."""
        robot_pose = self.get_robot_pose()
        if robot_pose is None:
            return

        robot_x, robot_y, _ = robot_pose

        if self.current_path is not None and self.path_state.is_goal_reached(robot_x, robot_y):
            self.get_logger().info('Frontier reached.')
            self.current_path = None
            self.current_goal = None
            self.path_state.clear_path()

        if self.current_path is None:
            centroid, path = self.choose_path((robot_x, robot_y))
            if centroid is None or path is None:
                self.get_logger().warn(
                    'No reachable frontier centroid found.',
                    throttle_duration_sec=2.0,
                )
                return

            self.current_goal = centroid
            self.current_path = path
            self.path_state.load_path(path)
            self.publish_path(path)

            self.get_logger().info(
                f'Selected centroid ({centroid[0]:.2f}, {centroid[1]:.2f}) '
                f'with {len(path)} path points.'
            )


def main(args=None):
    rclpy.init(args=args)
    node = PathGeneratorNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()