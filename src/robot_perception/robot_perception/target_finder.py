import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
from geometry_msgs.msg import Point


class TargetFinder(Node):

    def __init__(self):
        super().__init__('image_subscriber')

        self.subscription = self.create_subscription(
            Image,
            '/camera/image_raw',
            self.image_callback,
            10
        )

        self.bridge = CvBridge()
        self.get_logger().info("Camera subscriber started")

        self.target_pub = self.create_publisher(Point, '/target_pos', 10)
        

    def image_callback(self, msg):
        frame = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

        # Find brightest pixel region
        _, thresh = cv2.threshold(gray, 200, 255, cv2.THRESH_BINARY)

        M = cv2.moments(thresh)

        target = Point()

        if M["m00"] > 0:
            cx = int(M["m10"] / M["m00"])
            cy = int(M["m01"] / M["m00"])

            target.x = float(cx)
            target.y = float(cy)
            target.z = 1.0
        
        else:
            target.x = -1.0
            target.y = -1.0
            target.z = 0.0

        self.target_pub.publish(target)


def main(args=None):
    rclpy.init(args=args)
    node = TargetFinder()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()