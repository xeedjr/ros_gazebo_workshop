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
from crsf_parser import CRSFParser, PacketValidationStatus
from serial import Serial
from crsf_parser.payloads import PacketsTypes
from crsf_parser.handling import crsf_build_frame
from typing import Container
import socket

class RCJoyNode(Node):
    ser = None
    socket = None

    def __init__(self):
        super().__init__('rc_crsf_node')

        port = "/dev/ttyUSB0"

        # Initialize publisher
        self.rc_publisher = self.create_publisher(UInt16MultiArray, '/rc_input', 10)
        self.crsf_parser = CRSFParser(self.print_frame)
        if (port == "50003"):
            self.ser = Serial(port, 425000, timeout=2)
        else:
            self.sock = socket.socket(socket.AF_INET, # Internet
                                socket.SOCK_DGRAM) # UDP
            self.sock.bind(("127.0.0.1", int(port)))

        thread = threading.Thread(target=self.parse)
        thread.start()

    def print_frame(self, frame: Container, status: PacketValidationStatus) -> None:
        self.get_logger().info(f"""
        {status}
        {frame}
        """)

    def parse(self):
        input = bytearray()
        while True:
            if (self.ser != None):
                values = self.ser.read(100)
            else:
                values, addr = self.sock.recvfrom(100)
            input.extend(values)
            self.crsf_parser.parse_stream(input)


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
