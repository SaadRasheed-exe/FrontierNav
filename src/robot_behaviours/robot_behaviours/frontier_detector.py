import numpy as np

import rclpy
from rclpy.node import Node
from nav_msgs.msg import OccupancyGrid

from robot_behaviours.utils.frontier_algorithms import (
    FrontierDetectionAlgorithm,
    FrontierClusterer,
    CentroidCalculator,
)

from robot_behaviours.utils.frontier_publisher import (
    FrontierCellsPublisher,
    CentroidPublisher,
    GoalPublisher,
    GoalPosePublisher,
)

from robot_behaviours.utils.coordinate_transforms import MapMetadata, CoordinateTransform


class FrontierDetectorNode(Node):
    """Detects frontier cells in exploration task."""

    def __init__(self):
        super().__init__('frontier_detector')

        self.declare_parameter('min_frontier_size', 5)
        self.declare_parameter('maze_rows', 9)
        self.declare_parameter('maze_cols', 9)
        self.declare_parameter('maze_cell_size', 3.0)
        min_frontier_size = (
            self.get_parameter('min_frontier_size')
            .get_parameter_value()
            .integer_value
        )
        self.maze_rows = (
            self.get_parameter('maze_rows')
            .get_parameter_value()
            .integer_value
        )
        self.maze_cols = (
            self.get_parameter('maze_cols')
            .get_parameter_value()
            .integer_value
        )
        self.maze_cell_size = (
            self.get_parameter('maze_cell_size')
            .get_parameter_value()
            .double_value
        )

        self.detector = FrontierDetectionAlgorithm()
        self.clusterer = FrontierClusterer(min_cluster_size=min_frontier_size)
        self.centroid_calculator = CentroidCalculator()

        self.frontier_pub = FrontierCellsPublisher(self)
        self.centroid_pub = CentroidPublisher(self)
        self.goal_pub = GoalPublisher(self)
        self.pose_pub = GoalPosePublisher(self)

        self.map_msg = None
        self.map_sub = self.create_subscription(
            OccupancyGrid,
            '/map',
            self.map_callback,
            10
        )

        self.get_logger().info('Frontier detector started.')

    def map_callback(self, msg: OccupancyGrid) -> None:
        """
        Process new occupancy grid.

        Parameters
        ----------
        msg : OccupancyGrid
            New map data.
        """
        self.map_msg = msg
        grid = self._msg_to_grid(msg)

        try:
            frontiers = self.detector.detect(grid)
            clusters = self.clusterer.cluster(frontiers)

            if not clusters:
                self.get_logger().debug('No frontier clusters detected.')
                return

            # Compute centroids and navigation goals
            metadata = MapMetadata.from_occupancy_grid(msg)
            transform = CoordinateTransform(metadata)
            centroids = []
            goal_positions = []

            for cluster in clusters:
                try:
                    centroid = self.centroid_calculator.calculate_centroid(
                        cluster,
                        metadata.resolution,
                        metadata.origin_x,
                        metadata.origin_y,
                    )

                    if not self._is_within_maze_bounds(*centroid):
                        self.get_logger().debug(
                            'Dropping frontier centroid outside maze bounds: '
                            f'({centroid[0]:.2f}, {centroid[1]:.2f})'
                        )
                        continue

                    # Find valid free cell nearest to centroid
                    goal_cell = self.centroid_calculator.calculate_nearest_cell(
                        cluster,
                        grid,
                    )

                    goal_position = transform.grid_to_world(*goal_cell)
                    if not self._is_within_maze_bounds(*goal_position):
                        self.get_logger().debug(
                            'Dropping frontier goal outside maze bounds: '
                            f'({goal_position[0]:.2f}, {goal_position[1]:.2f})'
                        )
                        continue

                    centroids.append(centroid)
                    goal_positions.append(goal_position)

                except ValueError as e:
                    self.get_logger().warn(f'Cluster processing failed: {e}')
                    continue

            self.frontier_pub.publish(
                frontiers,
                msg.header.frame_id,
                metadata.resolution,
                metadata.origin_x,
                metadata.origin_y,
            )
            self.centroid_pub.publish(centroids, msg.header.frame_id)
            self.goal_pub.publish(goal_positions, msg.header.frame_id)
            self.pose_pub.publish(goal_positions, msg.header.frame_id)

            self.get_logger().info(
                f'Frontier cells: {len(frontiers)}, '
                f'clusters: {len(clusters)}, '
                f'valid centroids: {len(centroids)}, '
                f'valid goals: {len(goal_positions)}'
            )

        except Exception as e:
            self.get_logger().error(f'Frontier detection failed: {e}')

    def _is_within_maze_bounds(self, world_x: float, world_y: float) -> bool:
        """Return True when a world point lies inside the maze outer walls."""
        half_width = (self.maze_cols * self.maze_cell_size) / 2.0
        half_height = (self.maze_rows * self.maze_cell_size) / 2.0

        return (
            -half_width < world_x < half_width
            and -half_height < world_y < half_height
        )

    @staticmethod
    def _msg_to_grid(msg: OccupancyGrid) -> np.ndarray:
        """
        Convert OccupancyGrid message to numpy array.

        Parameters
        ----------
        msg : OccupancyGrid
            ROS message.

        Returns
        -------
        np.ndarray
            2D occupancy grid (height, width).
        """
        data = np.asarray(msg.data, dtype=np.int8)
        grid = data.reshape((msg.info.height, msg.info.width))
        return grid


def main(args=None):
    rclpy.init(args=args)
    node = FrontierDetectorNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()