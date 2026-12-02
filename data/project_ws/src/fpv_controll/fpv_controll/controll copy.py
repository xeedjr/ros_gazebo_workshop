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


class MotorControlNode(Node):
    in_yaw = 1500;
    in_thr = 1000;
    in_pitch = 1500;
    in_roll = 1500;
    l1_button = 0
    yaw_effort = 0

    yaw_imu_prew = 0
    roll_imu_prew = 0
    pitch_imu_prew = 0

    max_roll_dif = 5.0;
    max_pitch_dif = 5.0;
    max_yaw_dif = 20.0;
    max_input_perc = 100.0;
    last_timestamp = 0;

    vert_altitude = 0.0
    vert_speed = 0.0

    def __init__(self):
        super().__init__('motor_control_node')
        
        self.rc_lock = threading.Lock()

        # Initialize subscribers
        self.joystick_subscriber = self.create_subscription(Joy, '/joy', self.joystick_callback, 10)
        self.imu_subscriber = self.create_subscription(Imu, '/imu', self.imu_callback, 10)
        self.rc_input_subscriber = self.create_subscription(UInt16MultiArray, '/rc_input', self.rc_input_callback, 10)
        self.altimeter_subscriber = self.create_subscription(Altimeter, '/altimeter', self.altimeter_callback, 10)
        self.yaw_effort_subscriber = self.create_subscription(Float64, '/yaw_effort', self.yaw_effort_callback, QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))

        # Initialize publisher
        self.motor_speed_publisher = self.create_publisher(Actuators, 'fpv/gazebo/command/motor_speed', 10)
        
        self.pid_yaw_publisher = self.create_publisher(Float64MultiArray, 'pid_yaw', 10)
        self.pid_roll_publisher = self.create_publisher(Float64MultiArray, 'pid_roll', 10)
        self.pid_pitch_publisher = self.create_publisher(Float64MultiArray, 'pid_pitch', 10)
        self.rc_publisher = self.create_publisher(UInt16MultiArray, '/rc_input', 10)
        self.pid_angl_roll_publisher = self.create_publisher(Float64MultiArray, 'angl_pid_roll', 10)
        self.pid_angl_pitch_publisher = self.create_publisher(Float64MultiArray, 'angl_pid_pitch', 10)
        self.pid_yaw_effort_publisher = self.create_publisher(Float64MultiArray, 'yaw_effort_pid', 10)

        #RATE PID
        self.yaw_pid = PID(3, 0, 0, sample_time=None)
        self.yaw_pid.output_limits = (-200, 200)
        self.roll_pid = PID(1.2, 0.00, 0, sample_time=None)
        self.roll_pid.output_limits = (-300, 300)
        self.pitch_pid = PID(1.0, 0.1, 0, sample_time=None)
        self.pitch_pid.output_limits = (-300, 300)

        #Angle
        self.angle_roll_pid = PID(5, 3, 0, sample_time=None)
        self.angle_roll_pid.output_limits = (-300, 300)
        self.angle_pitch_pid = PID(5, 3, 0, sample_time=None)
        self.angle_pitch_pid.output_limits = (-300, 300)

        #Altitude
        self.vert_altitude_pos_pid = PID(1, 0, 0, sample_time=None)
        self.vert_altitude_pos_pid.output_limits = (0, 100)
        self.vert_speed_pos_pid = PID(50, 20, 0, sample_time=None)
        self.vert_speed_pos_pid.output_limits = (0, 100)
        self.vert_speed_pid_publisher = self.create_publisher(Float64MultiArray, 'vert_speed_pid', 10)

        # YAW-Effort PID
        self.yaw_effort_pid = PID(100, 80, 0, sample_time=None)
        self.yaw_effort_pid.output_limits = (-100, 100)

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

    def clamp(self, n, minn, maxn):
        if n < minn:
            return minn
        elif n > maxn:
            return maxn
        else:
            return n

    def yaw_effort_callback(self, msg):
        self.yaw_effort = (msg.data * -1.0) * -1.0

    def altimeter_callback(self, msg):
        self.vert_altitude = (msg.vertical_position * -1.0) * -1.0
        self.vert_speed = (msg.vertical_velocity * -1.0) * -1.0

    def joystick_callback_2(self, msg):
        # Radiomaster TX12
        # Process joystick data and calculate velocity
        in_yaw = msg.axes[3]*-1 * 500.0 + 1500
        in_thr = (1.0 + -1.0*msg.axes[2])/2.0 * 1000 + 1000;
        in_roll = msg.axes[0]*-1* 500.0 + 1500
        in_pitch = msg.axes[1]*-1* 500.0 + 1500
        rc_msg = UInt16MultiArray()
        rc_msg.data = (int(in_roll), int(in_pitch), int(in_yaw), int(in_thr))
        self.rc_publisher.publish(rc_msg)

    def joystick_callback(self, msg):
        # PS4
        # Process joystick data and calculate velocity
        in_yaw = msg.axes[0]*-1 * 500.0 + 1500
        in_thr = msg.axes[1] * 500.0 + 1500;
        in_roll = msg.axes[3]*-1* 500.0 + 1500
        in_pitch = msg.axes[4]* 500.0 + 1500
        l1_button = msg.buttons[4]

        rc_msg = UInt16MultiArray()
        rc_msg.data = (int(in_roll), int(in_pitch), int(in_yaw), int(in_thr), int(l1_button))
        self.rc_publisher.publish(rc_msg)

    def rc_input_callback(self, msg):
        with self.rc_lock:
            self.in_yaw = msg.data[2]
            self.in_thr = msg.data[3]
            self.in_roll = msg.data[0]
            self.in_pitch = msg.data[1]
            self.l1_button = msg.data[4]


    def imu_callback(self, msg):

        timestamp = msg.header.stamp.sec + msg.header.stamp.nanosec/1000000000.0

        dt = timestamp - self.last_timestamp
        #self.get_logger().info('imu msg: ' + str(dt))
        
        # Process IMU data if needed
        #self.get_logger().info('imu msg: ' + str(msg))
        # Current IMU rates deg/sec
        curr_yaw = math.degrees(msg.angular_velocity.z)
        curr_roll = math.degrees(msg.angular_velocity.x)
        curr_pitch = math.degrees(msg.angular_velocity.y)
        (roll, pitch, yaw) = self.euler_from_quaternion(msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w)
        curr_angl_roll = math.degrees(roll)
        curr_angl_pitch = math.degrees(pitch)

        #imu filtering
        curr_yaw = curr_yaw*0.2 + self.yaw_imu_prew*0.8
        self.yaw_imu_prew = curr_yaw
        curr_roll = curr_roll*0.2 + self.roll_imu_prew*0.8
        self.roll_imu_prew = curr_roll
        curr_pitch = curr_pitch*0.2 + self.pitch_imu_prew*0.8
        self.pitch_imu_prew = curr_pitch

        # Get controls rate deg/sec
        in_yaw = 0
        in_roll = 0
        in_pitch = 0
        desired_angl_roll = 0
        desired_angl_pitch = 0
        in_thr = 0
        with self.rc_lock:
            in_yaw = ((self.in_yaw - 1500) / 500) * 200 * -1.0
            #in_thr = ((self.in_thr - 1000) / 1000) * 60
            in_vertical_vel = ((self.in_thr - 1500) / 500) * 1.0 # +-0.5m/s
            #in_roll = ((self.in_roll - 1500) / 500) * 200
            #in_pitch = ((self.in_pitch - 1500) / 500) * 200
            desired_angl_roll = ((self.in_roll - 1500) / 500) * 20
            desired_angl_pitch = ((self.in_pitch - 1500) / 500) * 20


        #YAW L1Button overwrite
        if self.l1_button == 1:
            self.yaw_effort_pid.setpoint = 0.0
            yaw_rate = self.yaw_effort_pid(self.yaw_effort, dt=dt)
            in_yaw = yaw_rate

            pub_msg = Float64MultiArray()
            pub_msg.data = (float(0.0), float(self.yaw_effort), float(yaw_rate))
            self.pid_yaw_effort_publisher.publish(pub_msg)

        #Vertical Pos PIDs
        self.vert_speed_pos_pid.setpoint = in_vertical_vel
        thr_rate = self.vert_speed_pos_pid(self.vert_speed, dt=dt)

        vert_speed_pid_msg = Float64MultiArray()
        vert_speed_pid_msg.data = (float(in_vertical_vel), float(self.vert_speed), float(thr_rate))
        self.vert_speed_pid_publisher.publish(vert_speed_pid_msg)
        

        # Angle PID
        self.angle_roll_pid.setpoint = desired_angl_roll
        roll_rate = self.angle_roll_pid(curr_angl_roll, dt=dt)
        self.angle_pitch_pid.setpoint = desired_angl_pitch
        pitch_rate = self.angle_pitch_pid(curr_angl_pitch, dt=dt)

        angl_pid_roll_msg = Float64MultiArray()
        angl_pid_roll_msg.data = (float(desired_angl_roll), float(curr_angl_roll), float(roll_rate))
        self.pid_angl_roll_publisher.publish(angl_pid_roll_msg)

        angl_pid_pitch_msg = Float64MultiArray()
        angl_pid_pitch_msg.data = (float(desired_angl_pitch), float(curr_angl_pitch), float(pitch_rate))
        self.pid_angl_pitch_publisher.publish(angl_pid_pitch_msg)

        self.controll_loop_rate(curr_yaw, curr_roll, curr_pitch, in_yaw, roll_rate, pitch_rate, thr_rate, dt)

        self.last_timestamp = timestamp

    def controll_loop_rate(self, curr_yaw, curr_roll, curr_pitch, in_yaw, in_roll, in_pitch, in_thr, dt):
        #self.get_logger().info('thr in: ' + str(self.in_thr))
        #self.get_logger().info('thr in: ' + str(self.curr_yaw))

        in_roll = self.clamp(in_roll, -200, +200);
        in_pitch = self.clamp(in_pitch, -200, +200);
        in_yaw = self.clamp(in_yaw, -200, +200);
        in_thr = self.clamp(in_thr, 0, 100);
        
        self.roll_pid.tunings = (1.0, 0.4, 0)
        self.pitch_pid.tunings = (1.0, 0.4, 0)
        self.yaw_pid.tunings = (3, 0.5, 0)

        # PID
        self.yaw_pid.setpoint = in_yaw
        out_yaw = self.yaw_pid(curr_yaw, dt=dt)
        self.roll_pid.setpoint = in_roll
        out_roll = self.roll_pid(curr_roll, dt=dt)
        self.pitch_pid.setpoint = in_pitch
        out_pitch = self.pitch_pid(curr_pitch, dt=dt)

		# Output limiting
        out_roll = self.clamp(out_roll*-1.0, -100, +100);
        out_pitch = self.clamp(out_pitch*-1.0, -100, +100);
        out_yaw = self.clamp(out_yaw*-1.0, -100, +100);
        out_thr = in_thr

        #Trace
        pid_yaw_msg = Float64MultiArray()
        pid_yaw_msg.data = (float(in_yaw), float(curr_yaw), float(out_yaw))
        self.pid_yaw_publisher.publish(pid_yaw_msg)

        pid_roll_msg = Float64MultiArray()
        pid_roll_msg.data = (float(in_roll), float(curr_roll), float(out_roll))
        self.pid_roll_publisher.publish(pid_roll_msg)

        pid_pitch_msg = Float64MultiArray()
        pid_pitch_msg.data = (float(in_pitch), float(curr_pitch), float(out_pitch))
        self.pid_pitch_publisher.publish(pid_pitch_msg)

        self.frame_set(out_roll, out_pitch, out_yaw, out_thr)


    def frame_set(self, roll, pitch, yaw, throtal):
        front_l = throtal;
        front_r = throtal;
        rear_l = throtal;
        rear_r = throtal;

        # modify roll component
        dif = (self.max_roll_dif / self.max_input_perc * math.fabs(roll));
        if (roll > 0):
            front_l += dif;
            front_r -= dif;
            rear_l += dif;
            rear_r -= dif;
        else:
            front_l -= dif;
            front_r += dif;
            rear_l -= dif;
            rear_r += dif;
        
        # modify pitch component
        dif = (self.max_pitch_dif / self.max_input_perc * math.fabs(pitch));
        if (pitch > 0):
            front_l += dif;
            front_r += dif;
            rear_l -= dif;
            rear_r -= dif;
        else:
            front_l -= dif;
            front_r -= dif;
            rear_l += dif;
            rear_r += dif;
        
        # modify Yaw component
        dif = (self.max_yaw_dif / self.max_input_perc * math.fabs(yaw));
        if (yaw > 0):
            front_l -= dif;
            front_r += dif;
            rear_l += dif;
            rear_r -= dif;
        else:
            front_l += dif;
            front_r -= dif;
            rear_l -= dif;
            rear_r += dif;
        
        front_l = self.clamp(front_l, 0, 100);
        front_r = self.clamp(front_r, 0, 100);
        rear_l = self.clamp(rear_l, 0, 100);
        rear_r = self.clamp(rear_r, 0, 100);

        motor_speed_msg = Actuators()
        motor_speed_msg.velocity = (rear_r*20.0, front_r*20.0, rear_l*20.0, front_l*20.0)
        self.motor_speed_publisher.publish(motor_speed_msg)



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