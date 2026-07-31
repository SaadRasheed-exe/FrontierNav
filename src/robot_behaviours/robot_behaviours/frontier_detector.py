# robot_behaviours/frontier_detector.py
"""
Refactored frontier detector node using composition pattern.

Responsibilities:
- Receive occupancy grid updates
- Coordinate algorithm execution
- Publish results via publishers

Algorithm logic is separated and testable.
"""

import numpy as np

import rclpy
from rclpy.node import Node
from nav_msgs.msg import OccupancyGrid

# Import algorithm classes (no ROS dependencies)
from robot_behaviours.utils.frontier_algorithms import (
    FrontierDetectionAlgorithm,
    FrontierClusterer,
    CentroidCalculator,
)

# Import publishers
from robot_behaviours.utils.frontier_publisher import (
    FrontierCellsPublisher,
    CentroidPublisher,
    GoalPublisher,
    GoalPosePublisher,
)

# Import utilities
from robot_behaviours.utils.coordinate_transforms import MapMetadata, CoordinateTransform


class FrontierDetectorNode(Node):
    """Detects frontier cells in exploration task."""

    def __init__(self):
        super().__init__('frontier_detector')

        # Declare parameters
        self.declare_parameter('min_frontier_size', 5)
        min_frontier_size = (
            self.get_parameter('min_frontier_size')
            .get_parameter_value()
            .integer_value
        )

        # Algorithm instances (pure computation, no ROS)
        self.detector = FrontierDetectionAlgorithm()
        self.clusterer = FrontierClusterer(min_cluster_size=min_frontier_size)
        self.centroid_calculator = CentroidCalculator()

        # Publishers (visualization logic separated)
        self.frontier_pub = FrontierCellsPublisher(self)
        self.centroid_pub = CentroidPublisher(self)
        self.goal_pub = GoalPublisher(self)
        self.pose_pub = GoalPosePublisher(self)

        # State
        self.map_msg = None

        # Subscriptions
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

        # Convert to numpy grid
        grid = self._msg_to_grid(msg)

        try:
            # Execute detection pipeline
            frontiers = self.detector.detect(grid)
            clusters = self.clusterer.cluster(frontiers)

            if not clusters:
                self.get_logger().debug('No frontier clusters detected.')
                return

            # Compute centroids and navigation goals
            metadata = MapMetadata.from_occupancy_grid(msg)
            centroids = []
            goal_cells = []

            for cluster in clusters:
                try:
                    centroid = self.centroid_calculator.calculate_centroid(
                        cluster,
                        metadata.resolution,
                        metadata.origin_x,
                        metadata.origin_y,
                    )
                    centroids.append(centroid)

                    # Find valid free cell nearest to centroid
                    goal_cell = self.centroid_calculator.calculate_nearest_cell(
                        cluster,
                        grid,
                    )
                    goal_cells.append(goal_cell)

                except ValueError as e:
                    self.get_logger().warn(f'Cluster processing failed: {e}')
                    continue

            # Convert goal cells to world coordinates
            transform = CoordinateTransform(metadata)
            goal_positions = [
                transform.grid_to_world(x, y)
                for x, y in goal_cells
            ]

            # Publish all results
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

            # Log summary
            self.get_logger().info(
                f'Frontier cells: {len(frontiers)}, '
                f'clusters: {len(clusters)}, '
                f'valid goals: {len(goal_cells)}'
            )

        except Exception as e:
            self.get_logger().error(f'Frontier detection failed: {e}')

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