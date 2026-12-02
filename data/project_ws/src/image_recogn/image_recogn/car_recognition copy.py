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

class CarRecognitionNode(Node):


    def __init__(self):
        super().__init__('motor_control_node')
        
        # Initialize subscribers
        self.camera_subscriber = self.create_subscription(Image, '/camera', self.camera_img_callback, QoSProfile(depth=2, reliability=ReliabilityPolicy.BEST_EFFORT))

        # Initialize publisher
        self.camera_processed_publisher = self.create_publisher(Image, '/camera_processed', QoSProfile(depth=2, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.camera_cascade_time_publisher = self.create_publisher(Float64, '/camera_cascade_time', QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))

        self.cv_bridge = CvBridge()

        self.get_logger().info('imu msg: ' + str(cv2.data.haarcascades))

        # Load the pre-trained car detection classifier
        self.car_cascade = cv2.CascadeClassifier(cv2.data.haarcascades + 'haarcascade_car.xml')

        if self.car_cascade.empty():
            print("Error: Could not load the Haar cascade classifier.")
        
    def camera_img_callback(self, msg):
        # Convert ROS Image message to OpenCV image
        image = self.cv_bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')

        # Detect and highlight cars
        image = self.detect_and_highlight_cars(image)

        # Convert processed image back to ROS Image message
        processed_msg = self.cv_bridge.cv2_to_imgmsg(image, encoding='bgr8')

        # Publish the processed image
        self.camera_processed_publisher.publish(processed_msg)

    def detect_and_highlight_cars(self, image):
        return self.highlight_car(image)

    def highlight_car(self, input_image):
        # Convert the image to grayscale for better accuracy in object detection
        gray = cv2.cvtColor(input_image, cv2.COLOR_BGR2GRAY)

        start_time = time.time()

        # Detect cars in the image
        cars = self.car_cascade.detectMultiScale(gray, scaleFactor=1.1, minNeighbors=5, minSize=(5, 5))

        end_time = time.time()
        duration = end_time - start_time

        duration_msg = Float64()
        duration_msg.data = duration
        self.camera_cascade_time_publisher.publish(duration_msg)

        # Draw red boxes around detected cars
        for (x, y, w, h) in cars:
            cv2.rectangle(input_image, (x, y), (x+w, y+h), (0, 0, 255), 2)

        # Resize the image to 640x480
        resized_image = cv2.resize(input_image, (640, 480))

        return resized_image 

def main(args=None):
    rclpy.init(args=args)
    node = CarRecognitionNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
