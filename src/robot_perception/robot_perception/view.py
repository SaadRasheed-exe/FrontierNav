import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
from geometry_msgs.msg import Point


class ImageViewer(Node):

    def __init__(self):
        super().__init__('image_viewer')

        self.image_subscription = self.create_subscription(
            Image,
            '/camera/image_raw',
            self.image_callback,
            10
        )

        self.target_subscription = self.create_subscription(
            Point,
            '/target_pos',
            self.target_callback,
            10
        )

        self.bridge = CvBridge()
        self.get_logger().info("Camera viewer started")
        self.frame = None
        self.target = None

    def image_callback(self, msg):
        self.frame = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        self.display_image()

    def target_callback(self, msg):
        self.target = msg
        self.display_image()
    
    def display_image(self):
        if self.frame is not None:
            display_frame = self.frame.copy()
            if self.target is not None and self.target.z > 0:
                cv2.circle(display_frame, (int(self.target.x), int(self.target.y)), 5, (0, 0, 255), -1)
            cv2.imshow("Camera View", display_frame)
            cv2.waitKey(1)

def main(args=None):
    rclpy.init(args=args)
    node = ImageViewer()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()