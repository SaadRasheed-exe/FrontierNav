# robot_behaviours/safety/obstacle_detector.py
"""
Obstacle detection from LiDAR data.

Pure algorithm for detecting obstacles. No ROS node logic.
Can be used by multiple nodes independently.
"""

import math
from typing import Optional, List
from dataclasses import dataclass


@dataclass
class ObstacleDetectionResult:
    """Result of obstacle detection."""
    minimum_distance: Optional[float]
    is_obstacle_critical: bool  # Too close to stop
    is_obstacle_slow: bool      # Close enough to slow down
    angles_with_obstacles: List[float]  # Angles where obstacles detected


class LidarObstacleDetector:
    """Detects obstacles from LiDAR scan data."""

    def __init__(
        self,
        front_angle_degrees: float = 30.0,
        stop_distance: float = 0.35,
        slow_distance: float = 0.75,
    ):
        """
        Initialize detector.

        Parameters
        ----------
        front_angle_degrees : float
            Half-angle (in degrees) considered "front" of robot.
            E.g., 30° means ±30° = 60° total front field.
        stop_distance : float
            Distance threshold for emergency stop (meters).
        slow_distance : float
            Distance threshold for slowdown (meters).
        """
        self.front_angle_rad = math.radians(front_angle_degrees)
        self.stop_distance = stop_distance
        self.slow_distance = slow_distance

    def detect(self, ranges: List[float], angles: List[float]) -> ObstacleDetectionResult:
        """
        Detect obstacles in front sector.

        Parameters
        ----------
        ranges : List[float]
            LiDAR range measurements (same length as angles).
        angles : List[float]
            Angle for each measurement (in radians, relative to robot forward).

        Returns
        -------
        ObstacleDetectionResult
            Detection results with distances and flags.
        """
        min_distance = float('inf')
        obstacle_angles = []

        for distance, angle in zip(ranges, angles):

            # Only consider front sector
            if abs(angle) > self.front_angle_rad:
                continue

            # Ignore invalid measurements
            if not self._is_valid_range(distance):
                continue

            min_distance = min(min_distance, distance)

            # Track obstacles
            if distance <= self.slow_distance:
                obstacle_angles.append(angle)

        # Handle no valid measurements
        if min_distance == float('inf'):
            return ObstacleDetectionResult(
                minimum_distance=None,
                is_obstacle_critical=False,
                is_obstacle_slow=False,
                angles_with_obstacles=[],
            )

        return ObstacleDetectionResult(
            minimum_distance=min_distance,
            is_obstacle_critical=min_distance <= self.stop_distance,
            is_obstacle_slow=min_distance <= self.slow_distance,
            angles_with_obstacles=obstacle_angles,
        )

    def detect_from_scan_msg(self, scan_msg) -> ObstacleDetectionResult:
        """
        Detect obstacles from ROS LaserScan message.

        Parameters
        ----------
        scan_msg : sensor_msgs.msg.LaserScan
            LaserScan message.

        Returns
        -------
        ObstacleDetectionResult
            Detection results.
        """
        # Build angle list
        angles = [
            scan_msg.angle_min + i * scan_msg.angle_increment
            for i in range(len(scan_msg.ranges))
        ]

        return self.detect(scan_msg.ranges, angles)

    @staticmethod
    def _is_valid_range(distance: float) -> bool:
        """
        Check if a range measurement is valid.

        Parameters
        ----------
        distance : float
            Measured distance.

        Returns
        -------
        bool
            True if measurement is valid (finite and positive).
        """
        if math.isnan(distance):
            return False
        if math.isinf(distance):
            return False
        if distance <= 0:
            return False
        return True


class VelocityController:
    """
    Generates velocity commands with obstacle avoidance.
    
    Decouples velocity generation from path following algorithm.
    """

    def __init__(
        self,
        max_linear_velocity: float = 0.5,
        min_linear_velocity: float = 0.1,
        max_angular_velocity: float = 1.0,
    ):
        """
        Initialize controller.

        Parameters
        ----------
        max_linear_velocity : float
            Maximum forward velocity.
        min_linear_velocity : float
            Minimum forward velocity.
        max_angular_velocity : float
            Maximum turning velocity.
        """
        self.max_linear_velocity = max_linear_velocity
        self.min_linear_velocity = min_linear_velocity
        self.max_angular_velocity = max_angular_velocity

    def limit_angular_velocity(self, angular_vel: float) -> float:
        """
        Clamp angular velocity to limits.

        Parameters
        ----------
        angular_vel : float
            Desired angular velocity.

        Returns
        -------
        float
            Limited angular velocity.
        """
        return max(
            -self.max_angular_velocity,
            min(angular_vel, self.max_angular_velocity)
        )

    def compute_velocity_with_turn(self, angular_velocity: float) -> float:
        """
        Compute linear velocity based on turn sharpness.

        Slows down proportionally to turn angle to maintain control.

        Parameters
        ----------
        angular_velocity : float
            Desired angular velocity (should already be limited).

        Returns
        -------
        float
            Linear velocity.
        """
        # Compute turn factor: 1.0 for straight, 0.0 for sharp turn
        turn_factor = 1.0 - min(
            abs(angular_velocity) / self.max_angular_velocity,
            1.0
        )

        # Interpolate velocity based on turn
        linear_velocity = (
            self.min_linear_velocity
            + (self.max_linear_velocity - self.min_linear_velocity)
            * turn_factor
        )

        return linear_velocity

    def apply_obstacle_slowdown(
        self,
        linear_velocity: float,
        obstacle_distance: Optional[float],
        stop_distance: float,
        slow_distance: float,
    ) -> float:
        """
        Reduce velocity as obstacle approaches.

        Parameters
        ----------
        linear_velocity : float
            Desired linear velocity.
        obstacle_distance : float or None
            Distance to nearest obstacle.
        stop_distance : float
            Emergency stop threshold.
        slow_distance : float
            Start slowdown threshold.

        Returns
        -------
        float
            Adjusted linear velocity.
        """
        if obstacle_distance is None:
            return linear_velocity

        if obstacle_distance <= stop_distance:
            return 0.0

        if obstacle_distance >= slow_distance:
            return linear_velocity

        # Linear interpolation between stop and slow
        ratio = (obstacle_distance - stop_distance) / (slow_distance - stop_distance)
        return linear_velocity * ratio


# Example usage:
# detector = LidarObstacleDetector(front_angle_degrees=30.0)
# result = detector.detect_from_scan_msg(scan_message)
#
# if result.is_obstacle_critical:
#     print("STOP!")
# elif result.is_obstacle_slow:
#     print(f"Slow down: obstacle at {result.minimum_distance} m")
#
# controller = VelocityController()
# adjusted_vel = controller.apply_obstacle_slowdown(
#     desired_velocity, result.minimum_distance, stop_dist, slow_dist
# )