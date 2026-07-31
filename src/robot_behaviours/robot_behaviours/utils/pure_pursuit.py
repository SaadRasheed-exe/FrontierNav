# robot_behaviours/algorithms/path_following/pure_pursuit.py
"""
Pure Pursuit path following algorithm.

Pure computation with no ROS dependencies.
Easily testable and reusable.
"""

import math
from typing import Optional, Tuple, List


class PurePursuitController:
    """
    Pure Pursuit path following algorithm.

    Reference:
        Coulter, R. C. (1992). Implementation of the pure pursuit
        path tracking algorithm. Technical report, Carnegie Mellon University.
    """

    def __init__(
        self,
        lookahead_distance: float = 0.5,
        min_lookahead_distance: float = 0.3,
        max_linear_velocity: float = 0.5,
        min_linear_velocity: float = 0.1,
        max_angular_velocity: float = 1.0,
    ):
        """
        Initialize controller.

        Parameters
        ----------
        lookahead_distance : float
            Target lookahead distance (meters).
        min_lookahead_distance : float
            Minimum lookahead distance (meters).
        max_linear_velocity : float
            Maximum forward velocity (m/s).
        min_linear_velocity : float
            Minimum forward velocity (m/s).
        max_angular_velocity : float
            Maximum angular velocity (rad/s).
        """
        self.lookahead_distance = max(lookahead_distance, min_lookahead_distance)
        self.min_lookahead_distance = min_lookahead_distance
        self.max_linear_velocity = max_linear_velocity
        self.min_linear_velocity = min_linear_velocity
        self.max_angular_velocity = max_angular_velocity

    def find_lookahead_point(
        self,
        path_points: List[Tuple[float, float]],
        robot_x: float,
        robot_y: float,
    ) -> Optional[Tuple[float, float]]:
        """
        Find first path point at least lookahead_distance away.

        Parameters
        ----------
        path_points : List[Tuple[float, float]]
            Path as list of (x, y) points.
        robot_x : float
            Robot X position.
        robot_y : float
            Robot Y position.

        Returns
        -------
        Tuple[float, float] or None
            (x, y) of lookahead point, or None if path is empty.
        """
        if not path_points:
            return None

        lookahead = max(
            self.lookahead_distance,
            self.min_lookahead_distance
        )

        # Find closest point
        closest_index = 0
        closest_distance = float('inf')

        for i, (px, py) in enumerate(path_points):
            distance = math.sqrt(
                (px - robot_x) ** 2 + (py - robot_y) ** 2
            )

            if distance < closest_distance:
                closest_distance = distance
                closest_index = i

        # Find first point at lookahead distance
        for i in range(closest_index, len(path_points)):
            px, py = path_points[i]
            distance = math.sqrt(
                (px - robot_x) ** 2 + (py - robot_y) ** 2
            )

            if distance >= lookahead:
                return px, py

        # If whole remaining path is shorter, use goal
        return path_points[-1]

    def compute_velocity_command(
        self,
        robot_x: float,
        robot_y: float,
        robot_yaw: float,
        target_x: float,
        target_y: float,
    ) -> Tuple[float, float]:
        """
        Compute linear and angular velocity to reach target.

        Pure Pursuit curvature:
            curvature = 2 * y / L^2

        where:
            y = lateral target displacement (in robot frame)
            L = distance to target

        Parameters
        ----------
        robot_x : float
            Robot X position (world frame).
        robot_y : float
            Robot Y position (world frame).
        robot_yaw : float
            Robot yaw angle (radians).
        target_x : float
            Target X position (world frame).
        target_y : float
            Target Y position (world frame).

        Returns
        -------
        Tuple[float, float]
            (linear_velocity, angular_velocity)
        """
        # Vector to target
        dx = target_x - robot_x
        dy = target_y - robot_y

        # Transform to robot frame
        cos_yaw = math.cos(robot_yaw)
        sin_yaw = math.sin(robot_yaw)

        target_x_robot = cos_yaw * dx + sin_yaw * dy
        target_y_robot = -sin_yaw * dx + cos_yaw * dy

        # Distance to target
        distance = math.sqrt(
            target_x_robot ** 2 + target_y_robot ** 2
        )

        if distance < 0.001:
            return 0.0, 0.0

        # Pure Pursuit curvature
        curvature = 2.0 * target_y_robot / (distance * distance)

        # Base linear velocity
        linear_velocity = self.max_linear_velocity

        # Angular velocity from curvature
        angular_velocity = curvature * linear_velocity

        # Limit angular velocity
        angular_velocity = max(
            -self.max_angular_velocity,
            min(angular_velocity, self.max_angular_velocity)
        )

        # Slow down proportionally to turn sharpness
        turn_factor = 1.0 - min(
            abs(angular_velocity) / self.max_angular_velocity,
            1.0
        )

        linear_velocity = (
            self.min_linear_velocity
            + (self.max_linear_velocity - self.min_linear_velocity)
            * turn_factor
        )

        return linear_velocity, angular_velocity

    def get_goal_distance(
        self,
        robot_x: float,
        robot_y: float,
        goal_x: float,
        goal_y: float,
    ) -> float:
        """
        Calculate distance to goal.

        Parameters
        ----------
        robot_x : float
            Robot X position.
        robot_y : float
            Robot Y position.
        goal_x : float
            Goal X position.
        goal_y : float
            Goal Y position.

        Returns
        -------
        float
            Distance to goal (meters).
        """
        dx = goal_x - robot_x
        dy = goal_y - robot_y
        return math.sqrt(dx * dx + dy * dy)


class PathFollowingState:
    """Tracks state of path following."""

    def __init__(self, goal_tolerance: float = 0.15):
        """
        Initialize.

        Parameters
        ----------
        goal_tolerance : float
            Distance tolerance for reaching goal.
        """
        self.goal_tolerance = goal_tolerance
        self.is_following_path = False
        self.current_path = None
        self.path_index = 0

    def load_path(self, path_points: List[Tuple[float, float]]) -> None:
        """
        Load a new path to follow.

        Parameters
        ----------
        path_points : List[Tuple[float, float]]
            Path as list of (x, y) points.
        """
        self.current_path = path_points
        self.path_index = 0
        self.is_following_path = len(path_points) > 0

    def is_goal_reached(
        self,
        robot_x: float,
        robot_y: float,
    ) -> bool:
        """
        Check if robot reached path goal.

        Parameters
        ----------
        robot_x : float
            Robot X position.
        robot_y : float
            Robot Y position.

        Returns
        -------
        bool
            True if goal is within tolerance.
        """
        if not self.is_following_path or not self.current_path:
            return False

        goal_x, goal_y = self.current_path[-1]
        distance = math.sqrt(
            (goal_x - robot_x) ** 2 + (goal_y - robot_y) ** 2
        )

        return distance <= self.goal_tolerance

    def clear_path(self) -> None:
        """Clear current path."""
        self.current_path = None
        self.path_index = 0
        self.is_following_path = False


# Example usage:
# controller = PurePursuitController(lookahead_distance=0.5)
# state = PathFollowingState(goal_tolerance=0.15)
#
# state.load_path(path_points)
# while state.is_following_path:
#     target = controller.find_lookahead_point(
#         state.current_path, robot_x, robot_y
#     )
#     linear_vel, angular_vel = controller.compute_velocity_command(
#         robot_x, robot_y, robot_yaw, target[0], target[1]
#     )
#
#     if state.is_goal_reached(robot_x, robot_y):
#         state.clear_path()
#         break