from typing import List, Tuple
from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import Point, Pose, PoseArray


class FrontierCellsPublisher:
    """Publishes detected frontier cells as visualization markers."""

    def __init__(self, node, topic: str = '/frontier_cells'):
        """
        Initialize publisher.

        Parameters
        ----------
        node : rclpy.node.Node
            ROS node for creating publisher.
        topic : str
            Topic to publish on.
        """
        self.node = node
        self.publisher = node.create_publisher(Marker, topic, 10)

    def publish(
        self,
        frontier_cells: List[Tuple[int, int]],
        frame_id: str,
        resolution: float,
        origin_x: float,
        origin_y: float,
    ) -> None:
        """
        Publish frontier cells as point markers.

        Parameters
        ----------
        frontier_cells : List[Tuple[int, int]]
            List of (grid_x, grid_y) frontier cells.
        frame_id : str
            TF frame ID.
        resolution : float
            Grid resolution.
        origin_x : float
            Map origin X.
        origin_y : float
            Map origin Y.
        """

        # Delete previous markers
        del_marker = Marker()
        del_marker.header.frame_id = frame_id
        del_marker.header.stamp = self.node.get_clock().now().to_msg()
        del_marker.ns = 'frontiers'
        del_marker.id = 0
        del_marker.action = Marker.DELETEALL

        # Create new marker for frontier cells
        marker = Marker()
        marker.header.frame_id = frame_id
        marker.header.stamp = self.node.get_clock().now().to_msg()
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

        for grid_x, grid_y in frontier_cells:
            point = Point()
            point.x = origin_x + (grid_x + 0.5) * resolution
            point.y = origin_y + (grid_y + 0.5) * resolution
            point.z = 0.05
            marker.points.append(point)

        marker.lifetime.sec = 0
        self.publisher.publish(del_marker)
        self.publisher.publish(marker)


class CentroidPublisher:
    """Publishes frontier cluster centroids as sphere markers."""

    def __init__(self, node, topic: str = '/frontier_centroids'):
        """
        Initialize publisher.

        Parameters
        ----------
        node : rclpy.node.Node
            ROS node for creating publisher.
        topic : str
            Topic to publish on.
        """
        self.node = node
        self.publisher = node.create_publisher(MarkerArray, topic, 10)

    def publish(
        self,
        centroids: List[Tuple[float, float]],
        frame_id: str,
        color: str = 'red',
    ) -> None:
        """
        Publish centroids as sphere markers.

        Parameters
        ----------
        centroids : List[Tuple[float, float]]
            List of (world_x, world_y) centroid positions.
        frame_id : str
            TF frame ID.
        """

        # Delete previous markers
        del_marker_array = MarkerArray()
        del_marker = Marker()
        del_marker.header.frame_id = frame_id
        del_marker.header.stamp = self.node.get_clock().now().to_msg()
        del_marker.ns = 'frontier_centroids'
        del_marker.id = 0
        del_marker.action = Marker.DELETEALL
        del_marker_array.markers.append(del_marker)


        color_map = {
            'red': (1.0, 0.0, 0.0),
            'green': (0.0, 1.0, 0.0),
            'blue': (0.0, 0.0, 1.0),
        }
        r, g, b = color_map.get(color, (1.0, 0.0, 0.0))

        # Create new markers for centroids
        marker_array = MarkerArray()
        for i, (x, y) in enumerate(centroids):
            marker = Marker()
            marker.header.frame_id = frame_id
            marker.header.stamp = self.node.get_clock().now().to_msg()
            marker.ns = 'frontier_centroids'
            marker.id = i
            marker.type = Marker.SPHERE
            marker.action = Marker.ADD

            marker.pose.position.x = x
            marker.pose.position.y = y
            marker.pose.position.z = 0.15
            marker.pose.orientation.w = 1.0

            marker.scale.x = 0.1
            marker.scale.y = 0.1
            marker.scale.z = 0.1
            marker.color.r = r
            marker.color.g = g
            marker.color.b = b
            marker.color.a = 1.0

            marker.lifetime.sec = 0
            marker_array.markers.append(marker)

        self.publisher.publish(del_marker_array)
        self.publisher.publish(marker_array)


class GoalPublisher:
    """Publishes navigation goals (valid frontier cells) as markers."""

    def __init__(self, node, topic: str = '/frontier_goals'):
        """
        Initialize publisher.

        Parameters
        ----------
        node : rclpy.node.Node
            ROS node for creating publisher.
        topic : str
            Topic to publish on.
        """
        self.node = node
        self.publisher = node.create_publisher(MarkerArray, topic, 10)

    def publish(
        self,
        goal_positions: List[Tuple[float, float]],
        frame_id: str,
    ) -> None:
        """
        Publish navigation goals as sphere markers.

        Parameters
        ----------
        goal_positions : List[Tuple[float, float]]
            List of (world_x, world_y) goal positions.
        frame_id : str
            TF frame ID.
        """

        # Delete previous markers
        del_marker_array = MarkerArray()
        del_marker = Marker()
        del_marker.header.frame_id = frame_id
        del_marker.header.stamp = self.node.get_clock().now().to_msg()
        del_marker.ns = 'frontier_goals'
        del_marker.id = 0
        del_marker.action = Marker.DELETEALL
        del_marker_array.markers.append(del_marker)

        # Create new markers for navigation goals
        marker_array = MarkerArray()
        for i, (x, y) in enumerate(goal_positions):
            marker = Marker()
            marker.header.frame_id = frame_id
            marker.header.stamp = self.node.get_clock().now().to_msg()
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
            marker_array.markers.append(marker)

        self.publisher.publish(del_marker_array)
        self.publisher.publish(marker_array)


class GoalPosePublisher:
    """Publishes navigation goals as a PoseArray."""

    def __init__(self, node, topic: str = '/frontier_centroids_pose'):
        """
        Initialize publisher.

        Parameters
        ----------
        node : rclpy.node.Node
            ROS node for creating publisher.
        topic : str
            Topic to publish on.
        """
        self.node = node
        self.publisher = node.create_publisher(PoseArray, topic, 10)

    def publish(
        self,
        goal_positions: List[Tuple[float, float]],
        frame_id: str,
    ) -> None:
        """
        Publish goals as PoseArray.

        Parameters
        ----------
        goal_positions : List[Tuple[float, float]]
            List of (world_x, world_y) goal positions.
        frame_id : str
            TF frame ID.
        """
        pose_array = PoseArray()
        pose_array.header.frame_id = frame_id
        pose_array.header.stamp = self.node.get_clock().now().to_msg()

        for x, y in goal_positions:
            pose = Pose()
            pose.position.x = x
            pose.position.y = y
            pose.position.z = 0.0
            pose.orientation.w = 1.0
            pose_array.poses.append(pose)

        self.publisher.publish(pose_array)