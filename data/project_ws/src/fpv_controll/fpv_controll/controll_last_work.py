import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy, Imu
from actuator_msgs.msg import Actuators
from std_msgs.msg import Float64, Float64MultiArray
import math
from simple_pid import PID
from multiprocessing import Process, Value
import threading

class MotorControlNode(Node):
    in_yaw = None;
    in_thr = None;
    in_pitch = None;
    in_roll = None;

    yaw_imu_prew = 0
    roll_imu_prew = 0
    pitch_imu_prew = 0

    def __init__(self):
        super().__init__('motor_control_node')
        
        self.rc_lock = threading.Lock()

        # Initialize subscribers
        self.joystick_subscriber = self.create_subscription(Joy, '/joy', self.joystick_callback, 10)
        self.imu_subscriber = self.create_subscription(Imu, '/imu', self.imu_callback, 10)
        
        # Initialize publisher
        self.motor_speed_publisher = self.create_publisher(Actuators, 'fpv/gazebo/command/motor_speed', 10)
        
        self.pid_yaw_publisher = self.create_publisher(Float64MultiArray, 'pid_yaw', 10)
        self.pid_roll_publisher = self.create_publisher(Float64MultiArray, 'pid_roll', 10)
        self.pid_pitch_publisher = self.create_publisher(Float64MultiArray, 'pid_pitch', 10)
        
        self.yaw_pid = PID(2.4, 2.0, 0.005)
        self.yaw_pid.output_limits = (-1, 1)

        self.roll_pid = PID(0.1, 0, 0.005)
        self.roll_pid.output_limits = (-2, 2)

        self.pitch_pid = PID(0.1, 0, 0.005)
        self.pitch_pid.output_limits = (-2, 2)

    def clamp(self, n, minn, maxn):
        if n < minn:
            return minn
        elif n > maxn:
            return maxn
        else:
            return n
        
    def joystick_callback(self, msg):
        # Process joystick data and calculate velocity
        with self.rc_lock:
            self.in_yaw = (msg.axes[3] * -1.0) * -1.0
            #self.get_logger().info('imu msg2: ' + str(self.in_yaw))
            self.in_thr = (1.0 + -1.0*msg.axes[2])/2.0;
            self.in_roll = (msg.axes[0] * -1.0)
            self.in_pitch = (msg.axes[1] * -1.0)
        


    def imu_callback(self, msg):
        # Process IMU data if needed
        #self.get_logger().info('imu msg: ' + str(msg))
        d = math.degrees(msg.angular_velocity.z)
        curr_yaw = self.clamp(d, -100.0, 100.0) / 100.0
        curr_roll = math.degrees(msg.angular_velocity.x) / 500.0
        curr_pitch = math.degrees(msg.angular_velocity.y) / 500.0

        # Get controls
        in_yaw = 0
        in_roll = 0
        in_pitch = 0
        in_thr = 0
        with self.rc_lock:
            in_yaw = float(self.in_yaw)
            in_thr = float(self.in_thr)
            in_roll = float(self.in_roll)
            in_pitch = float(self.in_pitch)

        #self.get_logger().info('thr in: ' + str(self.in_thr))
        #self.get_logger().info('thr in: ' + str(self.curr_yaw))
        in_thr=in_thr

        throttl = in_thr * 2000;

        #YAW Start
        curr_yaw = curr_yaw*0.2 + self.yaw_imu_prew*0.8
        self.yaw_imu_prew = curr_yaw

        self.yaw_pid.setpoint = in_yaw
        out_yaw = self.yaw_pid(curr_yaw)

        diff_yaw = out_yaw * 100

        #self.get_logger().info('imu msg: ' + str(in_yaw))
        pid_yaw_msg = Float64MultiArray()
        pid_yaw_msg.data = (float(in_yaw), float(curr_yaw), float(out_yaw))
        self.pid_yaw_publisher.publish(pid_yaw_msg)
        #YAW End

        #ROLL Start
        curr_roll = curr_roll*0.2 + self.roll_imu_prew*0.8
        self.roll_imu_prew = curr_roll

        self.roll_pid.setpoint = in_roll
        out_roll = self.roll_pid(curr_roll)

        diff_roll = out_roll * 400

        pid_roll_msg = Float64MultiArray()
        pid_roll_msg.data = (float(in_roll), float(curr_roll), float(out_roll))
        self.pid_roll_publisher.publish(pid_roll_msg)
        #ROLL End

        #PITCH Start
        #if in_thr > 0.1:
        #    self.pitch_pid.Ki = 0.05
        #else:
        #    self.pitch_pid.Ki = 0.0
        #    self.pitch_pid.reset()
        
        curr_pitch = curr_pitch*0.2 + self.pitch_imu_prew*0.8
        self.pitch_imu_prew = curr_pitch

        self.pitch_pid.setpoint = in_pitch
        out_pitch = self.pitch_pid(curr_pitch)

        diff_pitch = out_pitch * 400

        pid_pitch_msg = Float64MultiArray()
        pid_pitch_msg.data = (float(in_pitch), float(curr_pitch), float(out_pitch))
        self.pid_pitch_publisher.publish(pid_pitch_msg)
        #PITCH End

        mot1 = self.clamp(throttl + diff_yaw + diff_roll + diff_pitch, 0.0, 2000.0)
        mot2 = self.clamp(throttl - diff_yaw + diff_roll - diff_pitch, 0.0, 2000.0)
        mot3 = self.clamp(throttl - diff_yaw - diff_roll + diff_pitch, 0.0, 2000.0)
        mot4 = self.clamp(throttl + diff_yaw - diff_roll - diff_pitch, 0.0, 2000.0)

        motor_speed_msg = Actuators()
        motor_speed_msg.velocity = (mot1, mot2, mot3, mot4)
        self.motor_speed_publisher.publish(motor_speed_msg)
        pass

def main(args=None):
    rclpy.init(args=args)
    motor_control_node = MotorControlNode()

    try:
        rclpy.spin(motor_control_node)
    except KeyboardInterrupt:
        pass

    motor_control_node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()










    def imu_callback_test(self, msg):
        # Process IMU data if needed
        #self.get_logger().info('imu msg: ' + str(msg))
        d = math.degrees(msg.angular_velocity.z)
        curr_yaw = self.clamp(d, -100.0, 100.0) / 100.0
        curr_roll = math.degrees(msg.angular_velocity.x) / 500.0
        curr_pitch = self.clamp(math.degrees(msg.angular_velocity.y), -100.0, 100.0) / 100.0

        # Get controls
        in_yaw = 0
        in_roll = 1.0
        in_thr = 1.0



        throttl = in_thr * 2000;

        #YAW Start
        curr_yaw = curr_yaw*0.2 + self.yaw_imu_prew*0.8
        self.yaw_imu_prew = curr_yaw

        self.yaw_pid.setpoint = in_yaw
        out_yaw = self.yaw_pid(curr_yaw)

        diff_yaw = out_yaw * 100

        #self.get_logger().info('imu msg: ' + str(in_yaw))
        pid_yaw_msg = Float64MultiArray()
        pid_yaw_msg.data = (float(in_yaw), float(curr_yaw), float(out_yaw))
        self.pid_yaw_publisher.publish(pid_yaw_msg)
        #YAW End

        #ROLL Start
        #curr_roll = curr_roll*0.2 + self.roll_imu_prew*0.8
        self.roll_imu_prew = curr_roll

        self.roll_pid.setpoint = in_roll
        out_roll = self.roll_pid(curr_roll)

        diff_roll = out_roll * 800

        pid_roll_msg = Float64MultiArray()
        pid_roll_msg.data = (float(in_roll), float(curr_roll), float(out_roll))
        self.pid_roll_publisher.publish(pid_roll_msg)
        #ROLL End

        mot1 = 2000.0
        mot2 = 2000.0
        mot3 = 0.0
        mot4 = 0.0

        motor_speed_msg = Actuators()
        motor_speed_msg.velocity = (mot1, mot2, mot3, mot4)
        self.motor_speed_publisher.publish(motor_speed_msg)
        pass