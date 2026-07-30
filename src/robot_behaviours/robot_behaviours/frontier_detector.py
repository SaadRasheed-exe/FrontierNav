import numpy as np
from collections import deque

import rclpy
from rclpy.node import Node

from nav_msgs.msg import OccupancyGrid
from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import Point, Pose, PoseArray


class FrontierDetector(Node):

    def __init__(self):
        super().__init__('frontier_detector')

        # --------------------------------------------------------------
        # Parameters
        # --------------------------------------------------------------

        self.declare_parameter('min_frontier_size', 5)

        self.min_frontier_size = (
            self.get_parameter('min_frontier_size')
            .get_parameter_value()
            .integer_value
        )

        # Latest map
        self.map_msg = None

        # --------------------------------------------------------------
        # Subscribers
        # --------------------------------------------------------------

        self.map_sub = self.create_subscription(
            OccupancyGrid,
            '/map',
            self.map_callback,
            10
        )

        # --------------------------------------------------------------
        # Publishers
        # --------------------------------------------------------------

        # Frontier cells
        self.frontier_pub = self.create_publisher(
            Marker,
            '/frontier_cells',
            10
        )

        # Geometric frontier centroids
        self.centroid_pub = self.create_publisher(
            MarkerArray,
            '/frontier_centroids',
            10
        )

        # Valid free cells nearest to frontier centroids
        #
        # This is the topic that exploration_node uses.
        self.centroid_pose_pub = self.create_publisher(
            PoseArray,
            '/frontier_centroids_pose',
            10
        )

        # Visualization of the actual valid navigation goals
        self.goal_marker_pub = self.create_publisher(
            MarkerArray,
            '/frontier_goals',
            10
        )

        self.get_logger().info(
            'Frontier detector started.'
        )

    # ------------------------------------------------------------------
    # Map callback
    # ------------------------------------------------------------------

    def map_callback(self, msg):

        self.map_msg = msg

        # Convert map data to 2D grid
        width = msg.info.width
        height = msg.info.height

        data = np.asarray(
            msg.data,
            dtype=np.int8
        )

        grid = data.reshape(
            (height, width)
        )

        # --------------------------------------------------------------
        # 1. Detect frontier cells
        # --------------------------------------------------------------

        frontiers = self.detect_frontiers(
            msg
        )

        # --------------------------------------------------------------
        # 2. Cluster frontier cells
        # --------------------------------------------------------------

        clusters = self.cluster_frontiers(
            frontiers
        )

        # Remove very small clusters
        clusters = [
            cluster
            for cluster in clusters
            if len(cluster) >= self.min_frontier_size
        ]

        # --------------------------------------------------------------
        # 3. Calculate geometric centroids
        # --------------------------------------------------------------

        centroids = [
            self.calculate_centroid(
                cluster,
                msg
            )
            for cluster in clusters
        ]

        # --------------------------------------------------------------
        # 4. Find valid free cell nearest to each centroid
        # --------------------------------------------------------------

        goal_cells = [
            self.find_nearest_free_cell(
                cluster,
                msg,
                grid
            )
            for cluster in clusters
        ]

        # Remove any failed results
        valid_goal_cells = [
            cell
            for cell in goal_cells
            if cell is not None
        ]

        # Convert valid goal cells to world coordinates
        goal_positions = [
            self.grid_to_world(
                cell[0],
                cell[1],
                msg
            )
            for cell in valid_goal_cells
        ]

        # --------------------------------------------------------------
        # 5. Publish
        # --------------------------------------------------------------

        self.publish_frontier_cells(
            frontiers,
            msg
        )

        # Geometric centroids for visualization
        self.publish_centroids(
            centroids,
            msg
        )

        # IMPORTANT:
        # PoseArray now contains VALID FREE CELLS,
        # not the potentially-invalid geometric centroids.
        self.publish_centroid_poses(
            goal_positions,
            msg
        )

        # Visualize the actual navigation goals
        self.publish_goal_markers(
            goal_positions,
            msg
        )

        self.get_logger().info(
            f'Frontier cells: {len(frontiers)}, '
            f'clusters: {len(clusters)}, '
            f'valid goals: {len(valid_goal_cells)}'
        )

    # ------------------------------------------------------------------
    # Frontier detection
    # ------------------------------------------------------------------

    def detect_frontiers(self, msg):
        """
        Find free cells that are adjacent to at least one unknown cell.

        OccupancyGrid values:
            -1  -> unknown
             0  -> free
            100 -> occupied

        Returns:
            List of (x, y) grid coordinates.
        """

        width = msg.info.width
        height = msg.info.height

        data = np.asarray(
            msg.data,
            dtype=np.int8
        )

        grid = data.reshape(
            (height, width)
        )

        frontier_cells = []

        for y in range(height):
            for x in range(width):

                # Frontier must be a free cell
                if grid[y, x] != 0:
                    continue

                # Check neighboring cells
                for nx, ny in self.get_neighbors(x, y):

                    if nx < 0 or nx >= width:
                        continue

                    if ny < 0 or ny >= height:
                        continue

                    # Unknown neighbor -> frontier
                    if grid[ny, nx] == -1:
                        frontier_cells.append(
                            (x, y)
                        )
                        break

        return frontier_cells

    # ------------------------------------------------------------------
    # Neighbor handling
    # ------------------------------------------------------------------

    def get_neighbors(self, x, y):
        """
        Return 8-connected neighboring cells.
        """

        return [
            (x - 1, y),
            (x + 1, y),
            (x, y - 1),
            (x, y + 1),

            (x - 1, y - 1),
            (x - 1, y + 1),
            (x + 1, y - 1),
            (x + 1, y + 1),
        ]

    # ------------------------------------------------------------------
    # Frontier clustering
    # ------------------------------------------------------------------

    def cluster_frontiers(self, frontier_cells):
        """
        Group neighboring frontier cells into clusters.

        Uses 8-connected neighborhood.
        """

        frontier_set = set(
            frontier_cells
        )

        visited = set()

        clusters = []

        for cell in frontier_cells:

            if cell in visited:
                continue

            cluster = []

            queue = deque(
                [cell]
            )

            visited.add(cell)

            while queue:

                current = queue.popleft()

                cluster.append(
                    current
                )

                x, y = current

                for neighbor in self.get_neighbors(
                    x,
                    y
                ):

                    if (
                        neighbor in frontier_set
                        and neighbor not in visited
                    ):

                        visited.add(
                            neighbor
                        )

                        queue.append(
                            neighbor
                        )

            clusters.append(
                cluster
            )

        return clusters

    # ------------------------------------------------------------------
    # Calculate geometric centroid
    # ------------------------------------------------------------------

    def calculate_centroid(self, cluster, msg):
        """
        Calculate the geometric centroid of a frontier cluster
        in world coordinates.

        This point is only used for visualization.
        It is NOT used as the A* goal.
        """

        resolution = msg.info.resolution

        origin_x = (
            msg.info.origin.position.x
        )

        origin_y = (
            msg.info.origin.position.y
        )

        grid_x = (
            sum(cell[0] for cell in cluster)
            / len(cluster)
        )

        grid_y = (
            sum(cell[1] for cell in cluster)
            / len(cluster)
        )

        world_x = (
            origin_x
            + (grid_x + 0.5) * resolution
        )

        world_y = (
            origin_y
            + (grid_y + 0.5) * resolution
        )

        return world_x, world_y

    # ------------------------------------------------------------------
    # Find nearest valid free cell
    # ------------------------------------------------------------------

    def find_nearest_free_cell(
        self,
        cluster,
        msg,
        grid
    ):
        """
        Find the free frontier cell closest to the geometric
        centroid of the frontier cluster.

        The returned cell is guaranteed to have occupancy value 0.

        Returns:
            (x, y) grid coordinate
            or None if no valid cell exists.
        """

        if not cluster:
            return None

        # Calculate centroid directly in grid coordinates.
        #
        # We intentionally do NOT convert to world coordinates
        # and back because that could introduce rounding errors.
        centroid_x = (
            sum(cell[0] for cell in cluster)
            / len(cluster)
        )

        centroid_y = (
            sum(cell[1] for cell in cluster)
            / len(cluster)
        )

        closest_cell = None
        closest_distance = float('inf')

        for x, y in cluster:

            # Safety check
            if grid[y, x] != 0:
                continue

            dx = x - centroid_x
            dy = y - centroid_y

            distance_squared = (
                dx * dx
                + dy * dy
            )

            if distance_squared < closest_distance:

                closest_distance = (
                    distance_squared
                )

                closest_cell = (
                    x,
                    y
                )

        return closest_cell

    # ------------------------------------------------------------------
    # Grid → World conversion
    # ------------------------------------------------------------------

    def grid_to_world(
        self,
        x,
        y,
        msg
    ):
        """
        Convert grid coordinates to world coordinates.
        """

        resolution = msg.info.resolution

        origin_x = (
            msg.info.origin.position.x
        )

        origin_y = (
            msg.info.origin.position.y
        )

        world_x = (
            origin_x
            + (x + 0.5) * resolution
        )

        world_y = (
            origin_y
            + (y + 0.5) * resolution
        )

        return world_x, world_y

    # ------------------------------------------------------------------
    # Publish frontier cells
    # ------------------------------------------------------------------

    def publish_frontier_cells(
        self,
        frontiers,
        msg
    ):

        marker = Marker()

        marker.header.frame_id = (
            msg.header.frame_id
        )

        marker.header.stamp = (
            self.get_clock()
            .now()
            .to_msg()
        )

        marker.ns = 'frontiers'
        marker.id = 0

        marker.type = Marker.POINTS
        marker.action = Marker.ADD

        marker.pose.orientation.w = 1.0

        marker.scale.x = 0.05
        marker.scale.y = 0.05

        marker.color.r = 0.3
        marker.color.g = 0.3
        marker.color.b = 0.3
        marker.color.a = 1.0

        for x, y in frontiers:

            point = Point()

            point.x = (
                msg.info.origin.position.x
                + (x + 0.5)
                * msg.info.resolution
            )

            point.y = (
                msg.info.origin.position.y
                + (y + 0.5)
                * msg.info.resolution
            )

            point.z = 0.05

            marker.points.append(
                point
            )

        marker.lifetime.sec = 0

        self.frontier_pub.publish(
            marker
        )

    # ------------------------------------------------------------------
    # Publish geometric centroids
    # ------------------------------------------------------------------

    def publish_centroids(
        self,
        centroids,
        msg
    ):

        marker_array = MarkerArray()

        for i, (x, y) in enumerate(
            centroids
        ):

            marker = Marker()

            marker.header.frame_id = (
                msg.header.frame_id
            )

            marker.header.stamp = (
                self.get_clock()
                .now()
                .to_msg()
            )

            marker.ns = (
                'frontier_centroids'
            )

            marker.id = i

            marker.type = Marker.SPHERE
            marker.action = Marker.ADD

            marker.color.r = 1.0
            marker.color.g = 0.0
            marker.color.b = 0.0
            marker.color.a = 1.0

            marker.pose.position.x = x
            marker.pose.position.y = y
            marker.pose.position.z = 0.15

            marker.pose.orientation.w = 1.0

            marker.scale.x = 0.1
            marker.scale.y = 0.1
            marker.scale.z = 0.1

            marker.lifetime.sec = 0

            marker_array.markers.append(
                marker
            )

        self.centroid_pub.publish(
            marker_array
        )

    # ------------------------------------------------------------------
    # Publish valid goal cells as PoseArray
    # ------------------------------------------------------------------

    def publish_centroid_poses(
        self,
        goal_positions,
        msg
    ):
        """
        Publish valid free cells nearest to each frontier centroid.

        NOTE:
        The topic name is retained as /frontier_centroids_pose
        so exploration_node does not need to change.
        """

        pose_array = PoseArray()

        pose_array.header.frame_id = (
            msg.header.frame_id
        )

        pose_array.header.stamp = (
            self.get_clock()
            .now()
            .to_msg()
        )

        for x, y in goal_positions:

            pose = Pose()

            pose.position.x = x
            pose.position.y = y
            pose.position.z = 0.0

            pose.orientation.w = 1.0

            pose_array.poses.append(
                pose
            )

        self.centroid_pose_pub.publish(
            pose_array
        )

    # ------------------------------------------------------------------
    # Publish valid navigation goals for RViz
    # ------------------------------------------------------------------

    def publish_goal_markers(
        self,
        goal_positions,
        msg
    ):
        """
        Publish the actual valid free cells that will be used
        as navigation goals.
        """

        marker_array = MarkerArray()

        for i, (x, y) in enumerate(
            goal_positions
        ):

            marker = Marker()

            marker.header.frame_id = (
                msg.header.frame_id
            )

            marker.header.stamp = (
                self.get_clock()
                .now()
                .to_msg()
            )

            marker.ns = 'frontier_goals'
            marker.id = i

            marker.type = Marker.SPHERE
            marker.action = Marker.ADD

            marker.pose.position.x = x
            marker.pose.position.y = y
            marker.pose.position.z = 0.2

            marker.pose.orientation.w = 1.0

            marker.scale.x = 0.15
            marker.scale.y = 0.15
            marker.scale.z = 0.15

            marker.color.r = 0.0
            marker.color.g = 1.0
            marker.color.b = 0.0
            marker.color.a = 1.0

            marker.lifetime.sec = 0

            marker_array.markers.append(
                marker
            )

        self.goal_marker_pub.publish(
            marker_array
        )


def main(args=None):

    rclpy.init(
        args=args
    )

    node = FrontierDetector()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    node.destroy_node()

    rclpy.shutdown()


if __name__ == '__main__':
    main()
