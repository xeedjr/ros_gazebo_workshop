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
from ultralytics import YOLO
import cv2
import numpy as np
from ultralytics import YOLO
from queue import Queue


from ultralytics.utils.checks import check_imshow
from ultralytics.utils.plotting import Annotator, colors

from collections import defaultdict

class CarRecognitionNode(Node):

    init_res = False
    curr_angl_roll = 0
    curr_angl_pitch = 0

    def __init__(self):
        super().__init__('car_recognition_node')
        
        # Initialize subscribers
        self.camera_subscriber = self.create_subscription(Image, '/camera', self.camera_img_callback, QoSProfile(depth=2, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.imu_subscriber = self.create_subscription(Imu, '/imu/data', self.imu_callback, 10)
        self.rc_input_subscriber = self.create_subscription(UInt16MultiArray, '/rc_input2', self.rc_input_callback, 10)

        # Initialize publisher
        self.camera_processed_publisher = self.create_publisher(Image, '/camera_processed', QoSProfile(depth=2, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.camera_cascade_time_publisher = self.create_publisher(Float64, '/camera_cascade_time', QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))
        self.yaw_effort_publisher = self.create_publisher(Float64MultiArray, '/yaw_effort', QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))

        self.cv_bridge = CvBridge()

        self.get_logger().info('imu msg: ' + str(cv2.data.haarcascades))

        # Initialize the tracker
        self.tracker = cv2.TrackerCSRT_create()
#        self.tracker = cv2.TrackerGOTURN()
#        parameter = cv2.TrackerGOTURN.Params()
#        parameter.modelBin = "./goturn.caffemodel"
#        parameter.modelTxt = "./goturn.prototxt"
#        self.tracker.create(parameters=parameter)
        self.cursor_queue = Queue()
        self.zoom_queue = Queue()
        self.tracker_inited = False
        self.zoom = 0.5

    def imu_callback(self, msg):
        (roll, pitch, yaw) = self.euler_from_quaternion(msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w)
        self.curr_angl_roll = math.degrees(roll)
        self.curr_angl_pitch = pitch

    def rc_input_callback(self, msg):
        zoom = 1/1000*(msg.data[0]-1000)
        if self.zoom_queue.empty():
            self.zoom_queue.put(zoom)
        #self.zoom_queue.put(flags)
        x = (msg.data[1]-1500)/500.0
        y = (msg.data[2]-1500)/500.0
        x = (x/3) +0.5
        y = (y/3) +0.5
        #revert y
        y = 1-y
        fix = 1/1000*(msg.data[3]-1000)
        if (x > 0.05) and (y > 0.05):
            if self.cursor_queue.empty() or fix == 1:
                self.cursor_queue.put((x, y, fix))


    def camera_img_callback(self, msg):
        start_time = time.time()
        # Convert ROS Image message to OpenCV image
        image = self.cv_bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        osd_image = np.zeros((image.shape[0], image.shape[1], 3), dtype=np.uint8)
        (height, width) = image.shape[:2] 

        c1 = 1.05
        c2 = 4
        f = 1
        fun = "tan"
        #image = self.custom_undistort(image, c1, c2, f, fun)

        # roll stabilize
        image = self.rotate_image_with_fov(image, 0, 0, 1.047)

        # stabilase horison
        image = self.shift_horizon_image_with_fov(image, 1.047)

        #self.record_video(image)

        if not self.zoom_queue.empty():
            self.zoom = self.zoom_queue.get()

        if not self.cursor_queue.empty():
            (x, y, fix) = self.cursor_queue.get()
            w = self.zoom*0.1
            h = self.zoom*0.1
            #self.get_logger().info('Coordinates: '+ str(x) +" "+  str(y) +" "+ str(fix))  
            
            cv2.rectangle(osd_image, 
                (int((x-w/2)*width), int((y-h/2)*height)), 
                (int((x+w/2)*width), int((y+h/2)*height)), 
                (0, 255, 0), 1)

            if (fix == 1.0):
                bbox = (int((x-w/2)*width), int((y-h/2)*height), int(w*width), int(h*height))
                self.tracker.init(image, bbox)
                self.tracker_inited = True
                #self.get_logger().info('fix: '+ str(x) +" "+  str(y) +" "+ str(fix))  

        if self.tracker_inited == True:
            success, new_bbox = self.tracker.update(image)
            if success:
                (x, y, w, h) = tuple(map(int, new_bbox))
                x = 1/width*(x+(w/2))
                y = 1/height*(y+(h/2))
                w = 1/width*(w)
                h = 1/height*(h)
                                
                cv2.rectangle(osd_image, 
                                (int((x-w/2)*width), int((y-h/2)*height)), 
                                (int((x+w/2)*width), int((y+h/2)*height)), 
                                (255, 0, 0), 1)

                self.calculate_effort(image,  x*width, y*height, 1.047)
            else:
                self.tracker_inited = False
                
        # add crossing
        osd_image = self.add_center_cross(osd_image)
       
        # Overlay OSD over image
        # Convert the image to grayscale
        gray = cv2.cvtColor(osd_image, cv2.COLOR_BGR2GRAY)
        # Threshold the image to create a binary mask
        _, mask = cv2.threshold(gray, 1, 255, cv2.THRESH_BINARY)
        # Invert the mask (optional, depending on your needs)
        osd_image_mask_inv = cv2.bitwise_not(mask)
        image_osd_cut = cv2.bitwise_and(image, image, mask=osd_image_mask_inv)
        image_with_osd = cv2.addWeighted(image_osd_cut, 1, osd_image, 1, 0)

        # Convert processed image back to ROS Image message
        processed_msg = self.cv_bridge.cv2_to_imgmsg(image_with_osd, encoding='bgr8')

        #publish process time
        duration = time.time() - start_time
        time_msg = Float64()
        time_msg.data = float(duration)
        self.camera_cascade_time_publisher.publish(time_msg)

        # Publish the processed image
        self.camera_processed_publisher.publish(processed_msg)

    def camera_img_callback_yolo(self, msg):
        start_time = time.time()
        # Convert ROS Image message to OpenCV image
        image = self.cv_bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        osd_image = np.zeros((image.shape[0], image.shape[1], 3), dtype=np.uint8)

        c1 = 1.05
        c2 = 4
        f = 1
        fun = "tan"
        image = self.custom_undistort(image, c1, c2, f, fun)

        # roll stabilize
        image = self.rotate_image_with_fov(image, 0, 0, 1.047)

        # stabilase horison
        image = self.shift_horizon_image_with_fov(image, 1.047)

        # Detect and highlight cars
        #image, det_x, det_y = self.detect_and_highlight_cars(image)
        #self.record_video(image)

        osd_image, det_x, det_y = self.yolo_detect_track(image, osd_image)

        # Calculate yaw effort
        if (det_x != None):
            #detected
            # Hardcoded initial bounding box (x, y, width, height)
            bbox = (det_x-5, det_y-5, 10, 10)
            self.tracker.init(image, bbox)
            self.init_res = True
            (x, y, w, h) = tuple(map(int, bbox))
            cv2.rectangle(osd_image, (x, y), (x + w, y + h), (0, 255, 0), 1)
            self.calculate_effort(image,  det_x, det_y, 1.047)
        else:
            #Not detected
            if self.init_res == True:
                # Update the tracker
                success, new_bbox = self.tracker.update(image)
                # Draw bounding box
                if success:
                    (x, y, w, h) = tuple(map(int, new_bbox))
                    cv2.rectangle(osd_image, (x, y), (x + w, y + h), (255, 0, 0), 1)

                    det_x = new_bbox[0]+ new_bbox[2]/2
                    det_y = new_bbox[1]+ new_bbox[3]/2
                    self.calculate_effort(image, det_x, det_y, 1.047)
        

        # add crossing
        osd_image = self.add_center_cross(osd_image)

        #osd_image = self.osd_add_text(osd_image, "Captured", 80, 20)

        # Overlay OSD over image
        image_with_osd = cv2.addWeighted(image, 1, osd_image, 1, 0)

        # Convert processed image back to ROS Image message
        processed_msg = self.cv_bridge.cv2_to_imgmsg(image_with_osd, encoding='bgr8')

        #publish process time
        duration = time.time() - start_time
        time_msg = Float64()
        time_msg.data = float(duration)
        self.camera_cascade_time_publisher.publish(time_msg)

        # Publish the processed image
        self.camera_processed_publisher.publish(processed_msg)

    def record_video(self, image):
        # Ensure the folder exists, create if not
        output_folder = 'output_images'
        if not os.path.exists(output_folder):
            os.makedirs(output_folder)

        # Generate a unique filename (you might need to modify this based on your use case)
        filename = os.path.join(output_folder, f'image_{len(os.listdir(output_folder)) + 1}.png')

        # Save the image in PNG format
        cv2.imwrite(filename, image)
        print(f"Image saved: {filename}")

    def calculate_effort(self, image, det_x, det_y, fov):
        (height, width) = image.shape[:2]   

        horisontal_rad_per_pixel = fov / width

        yaw_effort = (width/2 - det_x) * horisontal_rad_per_pixel
        alt_effort = (height/2 - det_y) * horisontal_rad_per_pixel * -1.0

        yaw_effort_msg = Float64MultiArray()
        yaw_effort_msg.data = (float(yaw_effort), float(alt_effort))
        self.yaw_effort_publisher.publish(yaw_effort_msg)

        return 0

    def osd_add_text(self, image, text, x_per, y_per):
        (height, width) = image.shape[:2]   
        # Define the text, font, and position
        font = cv2.FONT_HERSHEY_SIMPLEX
        position = (height/100*x_per, width/100*y_per)  # (x, y) coordinates

        # Define the font properties
        font_scale = 1
        font_thickness = 2
        font_color = (0, 255, 0)  # BGR format

        # Get the size of the text bounding box
        text_size = cv2.getTextSize(text, font, font_scale, font_thickness)[0]

        # Calculate the position for the bounding box
        box_x = position[0]
        box_y = position[1] - text_size[1]
        box_w = text_size[0]
        box_h = text_size[1]

        # Draw the bounding box
        cv2.rectangle(image, (box_x, box_y), (box_x + box_w, box_y + box_h), (0, 255, 0), 2)

        # Add the text to the image
        cv2.putText(image, text, position, font, font_scale, font_color, font_thickness)

        return image


    def shift_horizon_image_with_fov(self, image, fov):
        pitch = self.curr_angl_pitch - math.radians(0)
        (height, width) = image.shape[:2]  
        vert_fov = fov/width*height
        pixel_rad = fov/width

        image_shift_pixels = pitch/pixel_rad

        # Define the transformation matrix for shifting
        M = np.float32([[1, 0, 0], [0, 1, image_shift_pixels]])

        # Use the warpAffine function to apply the shift
        shifted_image = cv2.warpAffine(image, M, (width, height))

        return shifted_image

    def rotate_image_with_fov(self, image, roll, pitch, fov):
        (height, width) = image.shape[:2]
        center = (width / 2, height / 2)

        angle = self.curr_angl_roll * -1.0
        scale = 1.0
        matrix = cv2.getRotationMatrix2D(center, angle, scale)
        rotated_by_matrix = cv2.warpAffine(image, matrix, (width, height))

        return rotated_by_matrix

    def detect_and_highlight_cars(self, image):
        # Convert the image to HSV color space
        hsv_image = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)

        # Define the lower and upper bounds for the blue color in HSV
        lower_blue = np.array([100, 50, 50])
        upper_blue = np.array([140, 255, 255])

        # Create a mask to isolate the blue color
        mask = cv2.inRange(hsv_image, lower_blue, upper_blue)

        # Find contours in the mask
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        # Check if any contours are found
        if contours:
            # Find the contour with the maximum area
            max_contour = max(contours, key=cv2.contourArea)

            # Find the centroid of the contour
            M = cv2.moments(max_contour)
            if M["m00"] != 0:
                cx = int(M["m10"] / M["m00"])
                cy = int(M["m01"] / M["m00"])
            else:
                cx = None        
                cy=None
        else:
            cx = None        
            cy=None

        return (image, cx, cy)

    def custom_undistort(self, image, c1, c2, f, fun):
        h, w = image.shape[:2]

        # Calculate the undistorted image
        undistorted_image = image

        return undistorted_image

    def add_center_cross(self, image, cross_line_length=200):
        # Get the dimensions of the image
        (height, width) = image.shape[:2]

        # Calculate the center coordinates
        center = (width // 2, height // 2)

        # Draw horizontal line
        cv2.line(image, (center[0] - cross_line_length, center[1]), (center[0] + cross_line_length, center[1]), (0, 255, 0), 1)

        # Draw vertical line
        cv2.line(image, (center[0], center[1] - cross_line_length), (center[0], center[1] + cross_line_length), (0, 255, 0), 1)

        return image
            
    def euler_from_quaternion(self, x, y, z, w):
            """
            Convert a quaternion into euler angles (roll, pitch, yaw)
            roll is rotation around x in radians (counterclockwise)
            pitch is rotation around y in radians (counterclockwise)
            yaw is rotation around z in radians (counterclockwise)
            """
            t0 = +2.0 * (w * x + y * z)
            t1 = +1.0 - 2.0 * (x * x + y * y)
            roll_x = math.atan2(t0, t1)
        
            t2 = +2.0 * (w * y - z * x)
            t2 = +1.0 if t2 > +1.0 else t2
            t2 = -1.0 if t2 < -1.0 else t2
            pitch_y = math.asin(t2)
        
            t3 = +2.0 * (w * z + x * y)
            t4 = +1.0 - 2.0 * (y * y + z * z)
            yaw_z = math.atan2(t3, t4)
        
            return roll_x, pitch_y, yaw_z # in radians
    
    def yolo_init(self):
        self.track_history = defaultdict(lambda: [])
        self.model = YOLO("./uaz3.pt")
        self.names = self.model.model.names

    def yolo_track(self, image):
        results = self.model.track(image, persist=True, verbose=False)
        boxes = results[0].boxes.xyxy.cpu()

        if results[0].boxes.id is not None:

            # Extract prediction results
            clss = results[0].boxes.cls.cpu().tolist()
            track_ids = results[0].boxes.id.int().cpu().tolist()
            confs = results[0].boxes.conf.float().cpu().tolist()

            # Annotator Init
            annotator = Annotator(image, line_width=2)

            for box, cls, track_id, conf in zip(boxes, clss, track_ids, confs):
                lab = ":"+str(conf)
                annotator.box_label(box, color=colors(int(cls), True), label=lab)

                # Store tracking history
                track = self.track_history[track_id]
                track.append((int((box[0] + box[2]) / 2), int((box[1] + box[3]) / 2)))
                if len(track) > 30:
                    track.pop(0)

                # Plot tracks
                points = np.array(track, dtype=np.int32).reshape((-1, 1, 2))
                cv2.circle(image, (track[-1]), 7, colors(int(cls), True), -1)
                cv2.polylines(image, [points], isClosed=False, color=colors(int(cls), True), thickness=2)

        return image

    def yolo_detect_track(self, image, osd_image):
        results = self.model.track(image, persist=True, verbose=False)
        boxes = results[0].boxes.xyxy.cpu()

        det_x = None
        det_y = None

        # Annotator Init
        annotator = Annotator(osd_image, line_width=1)
    
        if results[0].boxes.id is not None:
            # Extract prediction results
            clss = results[0].boxes.cls.cpu().tolist()
            track_ids = results[0].boxes.id.int().cpu().tolist()
            confs = results[0].boxes.conf.float().cpu().tolist()

            for box, cls, track_id, conf in zip(boxes, clss, track_ids, confs):

                if conf > 0.8:
                    annotator.box_label(box, color=colors(int(cls), True), label=self.names[int(cls)]+":"+str(conf))

                    det_x = int((box[0] + box[2]) / 2)
                    det_y = int((box[1] + box[3]) / 2)

        return osd_image, det_x, det_y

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
