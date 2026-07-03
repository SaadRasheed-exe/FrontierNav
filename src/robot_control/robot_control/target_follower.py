import rclpy

from rclpy.node import Node

from geometry_msgs.msg import Point
from geometry_msgs.msg import TwistStamped


class TargetFollower(Node):

    def __init__(self):
        super().__init__('target_follower')

        self.subscription = self.create_subscription(
            Point,
            '/target_pos',
            self.callback,
            10)

        self.publisher = self.create_publisher(
            TwistStamped,
            '/diff_drive_controller/cmd_vel',
            10)

    def callback(self, msg):
        twist = TwistStamped()

        if msg.z == 0:

            twist.twist.linear.x = 0.0
            twist.twist.angular.z = 0.0

        else:

            k = 0.005
            error = 320 - msg.x

            twist.twist.linear.x = 0.2
            twist.twist.angular.z = k * error

        self.publisher.publish(twist)


def main():
    rclpy.init()
    node = TargetFollower()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()