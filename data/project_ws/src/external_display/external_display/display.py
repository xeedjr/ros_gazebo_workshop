import rclpy
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import Joy, Imu
from actuator_msgs.msg import Actuators
from std_msgs.msg import Float64, Float64MultiArray, UInt16MultiArray
from sensor_msgs.msg import Image
import math
from simple_pid import PID
from multiprocessing import Process, Value
import threading
import cv2
import numpy as np
from cv_bridge import CvBridge
import os
import time
from rclpy.qos import QoSProfile, ReliabilityPolicy
import cv2
from queue import Queue


class DisplayNode(Node):
    x = 0.0
    y = 0.0
    zoom = 0.5
    fix = 0.0

    def __init__(self):
        super().__init__('display_node')
        
        # Initialize subscribers
        self.camera_subscriber = self.create_subscription(Image, '/camera_processed', self.camera_img_callback, QoSProfile(depth=2, reliability=ReliabilityPolicy.BEST_EFFORT))

        # Initialize publisher
        #self.rc_publisher = self.create_publisher(UInt16MultiArray, '/rc_input2', QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))

        self.cv_bridge = CvBridge()
        self.zoom = 0.5
        cv2.namedWindow('image', cv2.WINDOW_NORMAL)
        #cv2.setWindowProperty('image', cv2.WND_PROP_FULLSCREEN, cv2.WINDOW_FULLSCREEN)
        cv2.setMouseCallback('image', self.draw_circle)

        # Create a timer with a callback function to be called at 50Hz
        self.timer_period = 1.0 / 50.0  # 50Hz
        self.timer = self.create_timer(self.timer_period, self.timer_callback)

    def timer_callback(self):
        # This method will be called at the specified frequency (50Hz)
        # You can perform any actions you want to be executed at this frequency here
        rc_msg = UInt16MultiArray()
        rc_msg.data = (int(1000+1000*self.zoom), 
                    int(1000+1000*self.x), 
                    int(1000+1000*self.y), 
                    int(1000+1000*self.fix))
        #self.rc_publisher.publish(rc_msg)
    
    def draw_circle(self, event, x, y, flags, param):
        if event == cv2.EVENT_MOUSEWHEEL:
            if flags > 0:
                self.zoom = min(self.zoom*1.1, 1.0)
            else:
                self.zoom = max(self.zoom/1.1, 0)

            return False
        elif event == cv2.EVENT_MOUSEMOVE:  
            self.x = 1.0/640*x
            self.y = 1.0/480*y

        elif event == cv2.EVENT_LBUTTONDOWN:
            self.fix = 1.0

        elif event == cv2.EVENT_LBUTTONUP:
            self.fix = 0.0


    def camera_img_callback(self, msg):
        start_time = time.time()
        # Convert ROS Image message to OpenCV image
        image = self.cv_bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        (height, width) = image.shape[:2] 

        cv2.imshow("image", image)
        # show one frame at a time
        key = cv2.waitKey(1)


def main(args=None):
    rclpy.init(args=args)
    node = DisplayNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
