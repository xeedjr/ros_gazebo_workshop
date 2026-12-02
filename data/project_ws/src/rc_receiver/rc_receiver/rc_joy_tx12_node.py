import rclpy
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import Joy, Imu
from ros_gz_interfaces.msg import Altimeter
from actuator_msgs.msg import Actuators
from std_msgs.msg import Float64, Float64MultiArray, UInt16MultiArray
import math
from simple_pid import PID
from multiprocessing import Process, Value
import threading
from rclpy.qos import QoSProfile, ReliabilityPolicy

class RCJoyNode(Node):

    def __init__(self):
        super().__init__('motor_control_node')
        
        # Initialize subscribers
        self.joystick_subscriber = self.create_subscription(Joy, '/joy', self.joystick_callback, 10)

        # Initialize publisher
        self.rc_publisher = self.create_publisher(UInt16MultiArray, '/rc_input', 10)


    def joystick_callback(self, msg):
        # Radiomaster TX12
        # Process joystick data and calculate velocity
        in_yaw = msg.axes[3]*-1 * 500.0 + 1500
        in_thr = (1.0 + -1.0*msg.axes[2])/2.0 * 1000 + 1000;
        in_roll = msg.axes[0]*-1* 500.0 + 1500
        in_pitch = msg.axes[1]*-1* 500.0 + 1500

        in_switch_B = msg.axes[5]*-1* 500.0 + 1500
        in_switch_E = msg.axes[4]*-1* 500.0 + 1500
        in_switch_C = msg.axes[6]*-1* 500.0 + 1500
        in_button_A = msg.buttons[0]* 500.0 + 1500
        in_button_D = msg.buttons[1]* 500.0 + 1500

        rc_msg = UInt16MultiArray()
        rc_msg.data = (int(in_roll), 
                       int(in_pitch), 
                       int(in_yaw), 
                       int(in_thr),
                       int(in_button_A),
                       int(in_switch_B),
                       int(in_switch_C),
                       int(in_button_D),
                       int(in_switch_E))
        self.rc_publisher.publish(rc_msg)

    def joystick_callback_1213(self, msg):
        # PS4
        # Process joystick data and calculate velocity
        in_yaw = msg.axes[0]*-1 * 500.0 + 1500
        in_thr = msg.axes[1] * 500.0 + 1500;
        in_roll = msg.axes[3]*-1* 500.0 + 1500
        in_pitch = msg.axes[4]* 500.0 + 1500
        l1_button = msg.buttons[4]

        rc_msg = UInt16MultiArray()
        rc_msg.data = (int(in_roll), 
                       int(in_pitch), 
                       int(in_yaw), 
                       int(in_thr), int(l1_button))
        self.rc_publisher.publish(rc_msg)


def main(args=None):
    rclpy.init(args=args)
    node = RCJoyNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
