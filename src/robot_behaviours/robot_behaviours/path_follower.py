"""Path follower node for frontier-based exploration.

The node subscribes to the path published by the path generator node and
drives the robot along it using a pure pursuit controller. It also
monitors the LiDAR scan to slow down or stop for nearby obstacles, and
runs a recovery behavior (back up + turn away + request a new path) if
it stays stuck too long.
"""

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Path
from sensor_msgs.msg import LaserScan

import tf2_ros

from robot_behaviours.utils.obstacle_detector import (
    LidarObstacleDetector,
    VelocityController,
)
from robot_behaviours.utils.pure_pursuit import (
    PathFollowingState,
    PurePursuitController,
)
from robot_behaviours.utils.tf_manager import TransformManager


class PathFollowerNode(Node):
    """Follow a published path with pure pursuit while avoiding obstacles."""

    def __init__(self):
        super().__init__('path_follower')

        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('robot_frame', 'base_link')
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('cmd_vel_topic', '/diff_drive_controller/cmd_vel')
        self.declare_parameter('path_topic', '/exploration_path')
        self.declare_parameter('control_frequency', 20.0)
        self.declare_parameter('goal_tolerance', 0.15)
        self.declare_parameter('obstacle_stop_distance', 0.35)
        self.declare_parameter('obstacle_slow_distance', 0.75)
        self.declare_parameter('front_angle', 30.0)
        self.declare_parameter('lookahead_distance', 0.5)
        self.declare_parameter('min_lookahead_distance', 0.3)
        self.declare_parameter('max_linear_velocity', 0.5)
        self.declare_parameter('min_linear_velocity', 0.1)
        self.declare_parameter('max_angular_velocity', 1.0)

        # --- Recovery behavior parameters ---
        # How long the robot can sit in the "critical obstacle" state before
        # we decide it's actually stuck (not just briefly clipping something).
        self.declare_parameter('stuck_timeout', 2.0)
        # Reverse speed / duration used to back away from the obstacle.
        self.declare_parameter('recovery_backup_speed', 0.12)
        self.declare_parameter('recovery_backup_duration', 1.5)
        # In-place rotation speed / duration to turn away from the obstacle.
        self.declare_parameter('recovery_rotate_speed', 0.6)
        self.declare_parameter('recovery_rotate_duration', 1.2)

        self.map_frame = self.get_parameter('map_frame').value
        self.robot_frame = self.get_parameter('robot_frame').value
        self.scan_topic = self.get_parameter('scan_topic').value
        self.cmd_vel_topic = self.get_parameter('cmd_vel_topic').value
        self.path_topic = self.get_parameter('path_topic').value
        self.control_frequency = self.get_parameter('control_frequency').value
        self.goal_tolerance = self.get_parameter('goal_tolerance').value
        self.obstacle_stop_distance = self.get_parameter('obstacle_stop_distance').value
        self.obstacle_slow_distance = self.get_parameter('obstacle_slow_distance').value
        self.front_angle = self.get_parameter('front_angle').value

        self.stuck_timeout = self.get_parameter('stuck_timeout').value
        self.recovery_backup_speed = self.get_parameter('recovery_backup_speed').value
        self.recovery_backup_duration = self.get_parameter('recovery_backup_duration').value
        self.recovery_rotate_speed = self.get_parameter('recovery_rotate_speed').value
        self.recovery_rotate_duration = self.get_parameter('recovery_rotate_duration').value

        self.latest_scan = None
        self.current_path = None

        # Recovery state machine: 'FOLLOWING' -> 'BACKUP' -> 'ROTATE' -> 'FOLLOWING'
        self.robot_state = 'FOLLOWING'
        self.stuck_since = None          # when we first saw a critical obstacle
        self.recovery_state_start = None  # when the current recovery phase began
        self.recovery_turn_sign = 1.0     # +1 = turn left, -1 = turn right

        self.controller = PurePursuitController(
            lookahead_distance=self.get_parameter('lookahead_distance').value,
            min_lookahead_distance=self.get_parameter('min_lookahead_distance').value,
            max_linear_velocity=self.get_parameter('max_linear_velocity').value,
            min_linear_velocity=self.get_parameter('min_linear_velocity').value,
            max_angular_velocity=self.get_parameter('max_angular_velocity').value,
        )
        self.obstacle_detector = LidarObstacleDetector(
            front_angle_degrees=self.front_angle,
            stop_distance=self.obstacle_stop_distance,
            slow_distance=self.obstacle_slow_distance,
        )
        self.velocity_controller = VelocityController(
            max_linear_velocity=self.get_parameter('max_linear_velocity').value,
            min_linear_velocity=self.get_parameter('min_linear_velocity').value,
            max_angular_velocity=self.get_parameter('max_angular_velocity').value,
        )
        self.path_state = PathFollowingState(goal_tolerance=self.goal_tolerance)

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.tf_manager = TransformManager(self.tf_buffer, self.get_logger())

        self.path_sub = self.create_subscription(
            Path,
            self.path_topic,
            self.path_callback,
            10,
        )
        self.scan_sub = self.create_subscription(
            LaserScan,
            self.scan_topic,
            self.scan_callback,
            10,
        )

        self.cmd_vel_pub = self.create_publisher(
            TwistStamped,
            self.cmd_vel_topic,
            10,
        )

        self.timer = self.create_timer(1.0 / self.control_frequency, self.control_loop)

        self.get_logger().info('Path follower started.')

    def path_callback(self, msg: Path) -> None:
        """Load a newly published path to follow."""
        path_points = [
            (pose_stamped.pose.position.x, pose_stamped.pose.position.y)
            for pose_stamped in msg.poses
        ]

        if not path_points:
            self.current_path = None
            self.path_state.clear_path()
            return

        # Don't let a new path interrupt an in-progress recovery maneuver;
        # it'll be picked up again once recovery finishes.
        self.current_path = path_points
        self.path_state.load_path(path_points)

    def scan_callback(self, msg: LaserScan) -> None:
        """Cache the latest LiDAR scan."""
        self.latest_scan = msg

    def get_robot_pose(self):
        """Return the robot pose in the map frame as (x, y, yaw)."""
        return self.tf_manager.get_pose_2d(self.map_frame, self.robot_frame)

    def stop_robot(self):
        """Publish a zero-velocity command."""
        cmd = TwistStamped()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.twist.linear.x = 0.0
        cmd.twist.linear.y = 0.0
        cmd.twist.linear.z = 0.0
        cmd.twist.angular.x = 0.0
        cmd.twist.angular.y = 0.0
        cmd.twist.angular.z = 0.0

        self.cmd_vel_pub.publish(cmd)

    def publish_twist(self, linear_x: float, angular_z: float):
        """Publish an arbitrary linear/angular velocity command."""
        cmd = TwistStamped()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.twist.linear.x = linear_x
        cmd.twist.angular.z = angular_z
        self.cmd_vel_pub.publish(cmd)

    def _elapsed_since(self, start_time) -> float:
        """Seconds elapsed since a cached rclpy.time.Time, using the node clock."""
        return (self.get_clock().now() - start_time).nanoseconds / 1e9

    def start_recovery(self, obstacle_result):
        """Begin the recovery maneuver: back up, then turn away from the wall."""
        # Decide which way to turn once we're backed up: turn away from
        # whichever side has more/closer obstacle readings. angles are in
        # radians relative to robot-forward, positive = left.
        angles = obstacle_result.angles_with_obstacles
        if angles:
            average_angle = sum(angles) / len(angles)
            # Obstacle is more to the left (positive) -> turn right (negative), and vice versa.
            self.recovery_turn_sign = -1.0 if average_angle >= 0.0 else 1.0
        else:
            self.recovery_turn_sign = 1.0

        self.get_logger().warn(
            'Robot stuck near an obstacle for over %.1fs. Starting recovery '
            '(backing up, then turning).' % self.stuck_timeout
        )

        self.robot_state = 'BACKUP'
        self.recovery_state_start = self.get_clock().now()
        self.stop_robot()

    def run_recovery(self):
        """Execute the current phase of the recovery maneuver."""
        if self.robot_state == 'BACKUP':
            elapsed = self._elapsed_since(self.recovery_state_start)
            if elapsed < self.recovery_backup_duration:
                # Drive straight backward, no turning, to get clear of the wall.
                self.publish_twist(-abs(self.recovery_backup_speed), 0.0)
                return
            # Backup phase done, move on to rotating away.
            self.robot_state = 'ROTATE'
            self.recovery_state_start = self.get_clock().now()

        if self.robot_state == 'ROTATE':
            elapsed = self._elapsed_since(self.recovery_state_start)
            if elapsed < self.recovery_rotate_duration:
                self.publish_twist(0.0, self.recovery_turn_sign * abs(self.recovery_rotate_speed))
                return
            # Recovery finished. Drop the current path so the planner has to
            # give us a new one instead of driving straight back into the wall.
            self.stop_robot()
            # self.current_path = None
            # self.path_state.clear_path()
            self.stuck_since = None
            self.robot_state = 'FOLLOWING'
            self.get_logger().info('Recovery complete.')

    def follow_path(self, robot_pose):
        """Compute and publish a pure pursuit velocity command."""
        if self.current_path is None or not self.current_path:
            self.stop_robot()
            return

        robot_x, robot_y, robot_yaw = robot_pose

        if self.path_state.is_goal_reached(robot_x, robot_y):
            self.get_logger().info('Frontier reached.')
            self.current_path = None
            self.path_state.clear_path()
            self.stop_robot()
            return

        target = self.controller.find_lookahead_point(
            self.current_path,
            robot_x,
            robot_y,
        )
        if target is None:
            self.get_logger().warn('Could not find a lookahead point.')
            self.stop_robot()
            return

        linear_velocity, angular_velocity = self.controller.compute_velocity_command(
            robot_x,
            robot_y,
            robot_yaw,
            target[0],
            target[1],
        )

        if self.latest_scan is not None:
            obstacle_result = self.obstacle_detector.detect_from_scan_msg(self.latest_scan)

            if obstacle_result.is_obstacle_critical:
                now = self.get_clock().now()
                if self.stuck_since is None:
                    self.stuck_since = now

                if self._elapsed_since(self.stuck_since) >= self.stuck_timeout:
                    self.start_recovery(obstacle_result)
                    return

                self.get_logger().warn(
                    'Obstacle too close. Stopping robot.',
                    throttle_duration_sec=1.0,
                )
                self.stop_robot()
                return
            else:
                # Obstacle cleared on its own (e.g. it moved) before we hit
                # the stuck timeout - reset the timer.
                self.stuck_since = None

            if obstacle_result.is_obstacle_slow:
                linear_velocity = self.velocity_controller.apply_obstacle_slowdown(
                    linear_velocity,
                    obstacle_result.minimum_distance,
                    self.obstacle_stop_distance,
                    self.obstacle_slow_distance,
                )

        self.publish_twist(linear_velocity, angular_velocity)

    def control_loop(self):
        """Run recovery if active, otherwise follow the currently loaded path."""
        if self.robot_state in ('BACKUP', 'ROTATE'):
            self.run_recovery()
            return

        robot_pose = self.get_robot_pose()
        if robot_pose is None:
            self.stop_robot()
            return

        self.follow_path(robot_pose)


def main(args=None):
    rclpy.init(args=args)
    node = PathFollowerNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_robot()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()