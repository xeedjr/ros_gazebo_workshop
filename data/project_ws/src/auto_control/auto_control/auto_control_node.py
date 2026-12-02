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

class AutoControlNode(Node):
    l1_button = 0
    switchB = 0
    yaw_effort = 0
    alt_effort = 0
    yaw_rc_overwrite = 1500;
    alt_rc_overwrite = 1500;
    pitch_rc_overwrite = 1500;
    last_timestamp = 0
    state = "initial";
    overwrite = False
    overwrite_hold = False
    roll_in = 1500
    pitch_in = 1500
    alt_in = 1500

    def __init__(self):
        super().__init__('motor_control_node')
        
        self.rc_lock = threading.Lock()


        # Initialize subscribers
        self.rc_input_subscriber = self.create_subscription(UInt16MultiArray, '/rc_input', self.rc_input_callback, 10)
        self.yaw_effort_subscriber = self.create_subscription(Float64MultiArray, '/yaw_effort', self.yaw_effort_callback, QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))
        self.imu_subscriber = self.create_subscription(Imu, '/imu', self.imu_callback, 10)

        # Initialize publisher
        self.pid_yaw_effort_publisher = self.create_publisher(Float64MultiArray, '/yaw_effort_pid', 10)
        self.pid_alt_effort_publisher = self.create_publisher(Float64MultiArray, '/alt_effort_pid', 10)
        self.rc_input_corrected_publisher = self.create_publisher(UInt16MultiArray, '/rc_input_corrected', 10)
        self.imu_speed_estimate_publisher = self.create_publisher(Float64MultiArray, '/imu_speed_estimate', 10)
        self.rc_publisher = self.create_publisher(UInt16MultiArray, '/rc_input2', QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))

        # YAW-Effort PID
        self.yaw_effort_pid = PID(150, 140, 0, sample_time=None)
        self.yaw_effort_pid.output_limits = (-500, 500)

        # ALT-Effort PID
        self.alt_effort_pid = PID(2000, 0, 0, sample_time=None)
        self.alt_effort_pid.output_limits = (-500, 500)

        # Create a timer to call the periodic_250hz_callback at 250 Hz
        self.timer_period = 1.0 / 250.0  # Period in seconds
        self.timer = self.create_timer(self.timer_period, self.periodic_250hz_callback)


    def clamp(self, n, minn, maxn):
        if n < minn:
            return minn
        elif n > maxn:
            return maxn
        else:
            return 

    def yaw_effort_callback(self, msg):
        self.yaw_effort = (msg.data[0] * -1.0)*-1.0
        self.alt_effort = (msg.data[1] * -1.0)*-1.0

    def rc_input_callback(self, msg):
        self.roll_in = msg.data[0]
        self.pitch_in = msg.data[1]
        self.alt_in = msg.data[3]

        self.l1_button = (msg.data[4]-1500)/500.0
        self.switchB = (msg.data[5]-1500)/500.0
        if self.overwrite == True:
            if self.overwrite_hold == True:
                msg.data[0] = int(1500)
                msg.data[1] = int(1500)
                msg.data[2] = int(1500)
                msg.data[3] = int(1500)
            else:
                msg.data[0] = int(1500)
                msg.data[1] = int(self.pitch_rc_overwrite)
                msg.data[2] = int(self.yaw_rc_overwrite)
                msg.data[3] = int(self.alt_rc_overwrite)
        self.rc_input_corrected_publisher.publish(msg)


    def periodic_250hz_callback(self):
        
        match self.state:
            case "Initial":
                self.state = "Manual"
            case "Manual":
                self.overwrite = False
                self.overwrite_hold = False
                #rclpy.get_logger().info("Transitioning from Manual to Hold" + str(self.switchB))
                if self.switchB == 1.0:
                    self.get_logger().info("Transitioning from Manual to Hold")
                    self.state = "Hold"
            case "Hold":
                self.overwrite = True
                self.overwrite_hold = True

                rc_msg = UInt16MultiArray()
                rc_msg.data = (int(self.alt_in), 
                            int(self.roll_in), 
                            int(self.pitch_in), 
                            int(1000+1000*0))
                self.rc_publisher.publish(rc_msg)

                if self.l1_button == 1.0:
                    self.get_logger().info("Transitioning from Hold to Navigate")
                    rc_msg = UInt16MultiArray()
                    rc_msg.data = (int(self.alt_in), 
                                int(self.roll_in), 
                                int(self.pitch_in), 
                                int(1000+1000*1))
                    self.rc_publisher.publish(rc_msg)
                    self.state = "Navigate"
            case "Navigate":
                self.yaw_effort_pid.setpoint = 0.0
                yaw_rate = self.yaw_effort_pid(self.yaw_effort, dt=1.0/250.0)
                self.yaw_rc_overwrite = 1500 + yaw_rate

                pub_msg = Float64MultiArray()
                pub_msg.data = (float(0.0), float(self.yaw_effort), float(yaw_rate))
                self.pid_yaw_effort_publisher.publish(pub_msg)

                self.alt_effort_pid.setpoint = 0.0
                alt_rate = self.alt_effort_pid(self.alt_effort, dt=1.0/250.0)
                self.alt_rc_overwrite = 1500 + alt_rate

                alt_pub_msg = Float64MultiArray()
                alt_pub_msg.data = (float(0.0), float(self.alt_effort), float(alt_rate))
                self.pid_alt_effort_publisher.publish(alt_pub_msg)


                pitch_angl = 1.0 - (math.fabs(alt_rate)/500.0)
                self.pitch_rc_overwrite = 1500 + 200.0*pitch_angl # 0 - 1.0 max forward

                self.overwrite = True
                self.overwrite_hold = False

                if self.l1_button == 0.0:
                    self.get_logger().info("Transitioning from Navigate to Manual")
                    self.state = "Manual"

            case _:
                self.state = "Initial"

    def imu_callback(self, msg):
        timestamp = msg.header.stamp.sec + msg.header.stamp.nanosec/1000000000.0
        dt = timestamp - self.last_timestamp
    
        if self.l1_button == 1:
            self.x_vel = self.x_vel+msg.linear_acceleration.x*dt*-1.0
            self.y_vel = self.y_vel+msg.linear_acceleration.y*dt*-1.0

            pub_msg = Float64MultiArray()
            pub_msg.data = (float(self.x_vel), float(self.y_vel))
            self.imu_speed_estimate_publisher.publish(pub_msg)
        else:
            self.x_vel = 0
            self.y_vel = 0

        self.last_timestamp = timestamp


def main(args=None):
    rclpy.init(args=args)
    node = AutoControlNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
