import sys, time
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2

topic = sys.argv[1] if len(sys.argv) > 1 else "/stereo/stereo_camera/left/image_rect"
out = sys.argv[2] if len(sys.argv) > 2 else "/root/data/camera_check.png"

rclpy.init()
node = Node("cam_capture")
bridge = CvBridge()
holder = {}

def cb(msg):
    holder["img"] = msg

node.create_subscription(Image, topic, cb, 10)
end = time.time() + 8
while time.time() < end and "img" not in holder:
    rclpy.spin_once(node, timeout_sec=0.5)

if "img" in holder:
    img = bridge.imgmsg_to_cv2(holder["img"], desired_encoding="bgr8")
    cv2.imwrite(out, img)
    print("SAVED", out, img.shape)
else:
    print("NO_IMAGE", topic)
node.destroy_node()
rclpy.shutdown()
