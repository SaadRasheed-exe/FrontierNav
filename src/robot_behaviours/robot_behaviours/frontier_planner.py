import math
import numpy as np

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import PoseArray, PoseStamped
from visualization_msgs.msg import Marker
from nav_msgs.msg import OccupancyGrid, Path

import tf2_ros
from tf2_ros import TransformException

from .path_planner import AStarPlanner


class FrontierPlanner(Node):

    def __init__(self):
        super().__init__('frontier_planner')

        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('robot_frame', 'base_link')

        self.map_frame = self.get_parameter(
            'map_frame'
        ).get_parameter_value().string_value

        self.robot_frame = self.get_parameter(
            'robot_frame'
        ).get_parameter_value().string_value


        self.frontier_centroids = []
        self.selected_frontier = None
        self.map_msg = None
        self.planner = AStarPlanner(obstacle_threshold=50)


        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(
            self.tf_buffer,
            self
        )


        self.centroid_sub = self.create_subscription(
            PoseArray,
            '/frontier_centroids_pose',
            self.centroid_callback,
            10
        )

        self.map_sub = self.create_subscription(
            OccupancyGrid,
            '/map',
            self.map_callback,
            10
        )


        self.selected_frontier_pub = self.create_publisher(
            PoseStamped,
            '/selected_frontier',
            10
        )

        self.selected_frontier_marker_pub = self.create_publisher(
            Marker,
            '/selected_frontier_marker',
            10
        )

        self.path_pub = self.create_publisher(
            Path,
            '/exploration_path',
            10
        )


        self.timer = self.create_timer(
            1.0,
            self.planning_loop
        )

        self.get_logger().info(
            'Selector node started.'
        )


    def centroid_callback(self, msg):

        self.frontier_centroids = []

        for pose in msg.poses:

            self.frontier_centroids.append(
                (
                    pose.position.x,
                    pose.position.y
                )
            )


    def map_callback(self, msg):
        self.map_msg = msg


    def get_robot_position(self):

        try:

            transform = self.tf_buffer.lookup_transform(
                self.map_frame,
                self.robot_frame,
                rclpy.time.Time()
            )

            x = transform.transform.translation.x
            y = transform.transform.translation.y

            return x, y

        except TransformException as ex:

            self.get_logger().warn(
                f'Could not get robot pose: {ex}',
                throttle_duration_sec=5.0
            )

            return None


    def calculate_distance(self, robot_position, frontier):

        robot_x, robot_y = robot_position
        frontier_x, frontier_y = frontier

        dx = frontier_x - robot_x
        dy = frontier_y - robot_y

        return math.sqrt(
            dx * dx + dy * dy
        )


    def select_best_frontier(self, robot_position):

        if not self.frontier_centroids:
            return None

        best_frontier = None
        best_distance = float('inf')

        for frontier in self.frontier_centroids:

            distance = self.calculate_distance(
                robot_position,
                frontier
            )

            self.get_logger().debug(
                f'Frontier ({frontier[0]:.2f}, '
                f'{frontier[1]:.2f}) '
                f'distance = {distance:.2f} m'
            )

            if distance < best_distance:

                best_distance = distance
                best_frontier = frontier

        return best_frontier


    def world_to_grid(self, x, y):

        resolution = self.map_msg.info.resolution

        origin_x = self.map_msg.info.origin.position.x
        origin_y = self.map_msg.info.origin.position.y

        grid_x = int(
            (x - origin_x) / resolution
        )

        grid_y = int(
            (y - origin_y) / resolution
        )

        return grid_x, grid_y


    def grid_to_world(self, x, y):

        resolution = self.map_msg.info.resolution

        origin_x = self.map_msg.info.origin.position.x
        origin_y = self.map_msg.info.origin.position.y

        world_x = (
            origin_x
            + (x + 0.5) * resolution
        )

        world_y = (
            origin_y
            + (y + 0.5) * resolution
        )

        return world_x, world_y


    def planning_loop(self):

        # No frontier information yet
        if not self.frontier_centroids:
            self.get_logger().info(
                'No frontiers detected.',
                throttle_duration_sec=5.0
            )
            return

        robot_position = self.get_robot_position()

        if robot_position is None:
            self.get_logger().warn(
                'Could not get robot position.',
                throttle_duration_sec=1.0
            )
            return

        # Select closest frontier
        best_frontier = self.select_best_frontier(
            robot_position
        )

        print(f'Best frontier: {best_frontier}')

        if best_frontier is None:
            print('No best frontier found.')
            return

        distance = self.calculate_distance(
            robot_position,
            best_frontier
        )

        self.get_logger().info(
            f'Best frontier: '
            f'({best_frontier[0]:.2f}, '
            f'{best_frontier[1]:.2f}) '
            f'distance: {distance:.2f} m'
        )

        # Publish selected frontier
        self.publish_selected_frontier(
            best_frontier
        )

        self.publish_selected_frontier_marker(
            best_frontier
        )

        path = self.plan_to_frontier(
            robot_position,
            best_frontier
        )

        if path is None:
            self.get_logger().warn(
                'No path found to selected frontier.'
            )
            return

        self.get_logger().info(
            f'Path found with {len(path)} cells.'
        )

        self.publish_path(path)


    def plan_to_frontier(self, robot_position, frontier):

        if self.map_msg is None:
            self.get_logger().warn(
                'No map received yet.',
                throttle_duration_sec=5.0
            )
            return None

        robot_x, robot_y = robot_position
        frontier_x, frontier_y = frontier

        start = self.world_to_grid(
            robot_x,
            robot_y
        )

        goal = self.world_to_grid(
            frontier_x,
            frontier_y
        )

        data = np.asarray(
            self.map_msg.data,
            dtype=np.int8
        )

        width = self.map_msg.info.width
        height = self.map_msg.info.height

        grid = data.reshape(
            (height, width)
        )
        
        path = self.planner.plan(
            grid,
            start,
            goal
        )

        return path


    def publish_selected_frontier(self, frontier):

        msg = PoseStamped()

        msg.header.frame_id = self.map_frame
        msg.header.stamp = self.get_clock().now().to_msg()

        msg.pose.position.x = frontier[0]
        msg.pose.position.y = frontier[1]
        msg.pose.position.z = 0.0

        msg.pose.orientation.w = 1.0

        self.selected_frontier_pub.publish(msg)


    def publish_selected_frontier_marker(self, frontier):

        marker = Marker()

        marker.header.frame_id = self.map_frame
        marker.header.stamp = self.get_clock().now().to_msg()

        marker.ns = 'selected_frontier'
        marker.id = 0

        marker.type = Marker.SPHERE
        marker.action = Marker.ADD

        marker.pose.position.x = frontier[0]
        marker.pose.position.y = frontier[1]
        marker.pose.position.z = 0.2

        marker.pose.orientation.w = 1.0

        marker.scale.x = 0.1
        marker.scale.y = 0.1
        marker.scale.z = 0.1

        marker.color.r = 0.0
        marker.color.g = 1.0
        marker.color.b = 0.0
        marker.color.a = 1.0

        marker.lifetime.sec = 0

        self.selected_frontier_marker_pub.publish(
            marker
        )


    def publish_path(self, path):

        msg = Path()

        msg.header.frame_id = self.map_frame
        msg.header.stamp = self.get_clock().now().to_msg()

        for grid_x, grid_y in path:

            world_x, world_y = self.grid_to_world(
                grid_x,
                grid_y
            )

            pose = PoseStamped()

            pose.header = msg.header

            pose.pose.position.x = world_x
            pose.pose.position.y = world_y
            pose.pose.position.z = 0.0

            pose.pose.orientation.w = 1.0

            msg.poses.append(pose)

        self.path_pub.publish(msg)


def main(args=None):

    rclpy.init(args=args)

    node = FrontierPlanner()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()