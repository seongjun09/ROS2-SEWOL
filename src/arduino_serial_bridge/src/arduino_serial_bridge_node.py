#!/usr/bin/env python3

import math
import time

import rclpy
from rclpy.node import Node

import serial

from geometry_msgs.msg import Quaternion
from geometry_msgs.msg import TransformStamped
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from sensor_msgs.msg import MagneticField
from tf2_ros import TransformBroadcaster


class ArduinoSerialBridge(Node):
    def __init__(self):
        super().__init__('arduino_serial_bridge')

        self.declare_parameter('serial_port', '/dev/ttyACM0')
        self.declare_parameter('baud_rate', 115200)
        self.declare_parameter('wheel_diameter', 0.15)
        self.declare_parameter('base_width', 0.28)
        self.declare_parameter('encoder_ppr', 600)
        self.declare_parameter('max_speed', 1.5)

        self.serial_port = self.get_parameter('serial_port').value
        self.baud_rate = int(self.get_parameter('baud_rate').value)
        self.wheel_diameter = float(self.get_parameter('wheel_diameter').value)
        self.base_width = float(self.get_parameter('base_width').value)
        self.encoder_ppr = int(self.get_parameter('encoder_ppr').value)
        self.max_speed = float(self.get_parameter('max_speed').value)

        self.wheel_circumference = math.pi * self.wheel_diameter
        self.pulses_per_meter = self.encoder_ppr * 4.0 / self.wheel_circumference

        self.left_encoder = 0
        self.right_encoder = 0
        self.prev_left_encoder = 0
        self.prev_right_encoder = 0

        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0

        self.target_left = 0.0
        self.target_right = 0.0
        self.left_speed = 0.0
        self.right_speed = 0.0
        self.last_odom_time = self.get_clock().now()

        self.ser = None
        self.open_serial()

        self.imu_pub = self.create_publisher(Imu, '/imu', 10)
        self.mag_pub = self.create_publisher(MagneticField, '/mag', 10)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.cmd_sub = self.create_subscription(Twist, '/cmd_vel', self.cmd_vel_callback, 10)
        self.tf_broadcaster = TransformBroadcaster(self)

        self.read_timer = self.create_timer(0.01, self.read_serial_loop)
        self.cmd_timer = self.create_timer(0.02, self.send_motor_command)
        self.odom_timer = self.create_timer(0.05, self.publish_odom)

        self.get_logger().info('Arduino serial bridge started')

    def open_serial(self):
        try:
            self.ser = serial.Serial(self.serial_port, self.baud_rate, timeout=0.01)
            time.sleep(2.0)
            self.ser.reset_input_buffer()
            self.ser.reset_output_buffer()
            self.get_logger().info('Serial connected: %s @ %d' % (self.serial_port, self.baud_rate))
        except Exception as e:
            self.ser = None
            self.get_logger().error('Failed to open serial port: %s' % str(e))

    def cmd_vel_callback(self, msg):
        target_lin = msg.linear.x
        target_ang = msg.angular.z
        half_base = self.base_width / 2.0

        left_target = target_lin - target_ang * half_base
        right_target = target_lin + target_ang * half_base

        if abs(left_target) > self.max_speed:
            left_target = self.max_speed * left_target / abs(left_target)
        if abs(right_target) > self.max_speed:
            right_target = self.max_speed * right_target / abs(right_target)

        self.target_left = left_target
        self.target_right = right_target

    def send_motor_command(self):
        if self.ser is None:
            return
        if not self.ser.is_open:
            return

        k = 0.3
        self.left_speed = self.left_speed + (self.target_left - self.left_speed) * k
        self.right_speed = self.right_speed + (self.target_right - self.right_speed) * k

        left_pwm = int(self.left_speed * 80.0)
        right_pwm = int(self.right_speed * 80.0)

        if left_pwm > 255:
            left_pwm = 255
        if left_pwm < -255:
            left_pwm = -255
        if right_pwm > 255:
            right_pwm = 255
        if right_pwm < -255:
            right_pwm = -255

        try:
            tx_line = 'CMD,%d,%d\n' % (left_pwm, right_pwm)
            self.ser.write(tx_line.encode('utf-8'))
        except Exception as e:
            self.get_logger().error('Serial write error: %s' % str(e))

    def read_serial_loop(self):
        if self.ser is None:
            return
        if not self.ser.is_open:
            return

        try:
            while self.ser.in_waiting > 0:
                raw = self.ser.readline()
                try:
                    line = raw.decode('utf-8', errors='ignore').strip()
                except Exception:
                    line = ''

                if len(line) == 0:
                    continue

                if line.startswith('IMU,'):
                    self.process_imu_line(line)
                elif line.startswith('ENC,'):
                    self.process_encoder_line(line)
                else:
                    self.get_logger().debug('Serial RX ignored: %s' % line)
        except Exception as e:
            self.get_logger().error('Serial read error: %s' % str(e))

    def process_imu_line(self, line):
        try:
            parts = line.split(',')
            if len(parts) < 7:
                self.get_logger().warn('Invalid IMU line: %s' % line)
                return

            gyro_x = float(parts[1])
            gyro_y = float(parts[2])
            gyro_z = float(parts[3])
            accel_x = float(parts[4])
            accel_y = float(parts[5])
            accel_z = float(parts[6])

            mag_x_ut = 0.0
            mag_y_ut = 0.0
            mag_z_ut = 0.0
            has_mag = False

            if len(parts) >= 10:
                mag_x_ut = float(parts[7])
                mag_y_ut = float(parts[8])
                mag_z_ut = float(parts[9])
                has_mag = True

            now_msg = self.get_clock().now().to_msg()

            imu = Imu()
            imu.header.stamp = now_msg
            imu.header.frame_id = 'imu_link'

            # Arduino already sends MPU-9250 values in ROS units.
            # gyro: rad/s, acceleration: m/s^2
            imu.angular_velocity.x = gyro_x
            imu.angular_velocity.y = gyro_y
            imu.angular_velocity.z = gyro_z
            imu.linear_acceleration.x = accel_x
            imu.linear_acceleration.y = accel_y
            imu.linear_acceleration.z = accel_z

            # Orientation is not calculated in Arduino. Use -1 according to sensor_msgs/Imu convention.
            imu.orientation_covariance[0] = -1.0
            imu.angular_velocity_covariance[0] = 0.01
            imu.angular_velocity_covariance[4] = 0.01
            imu.angular_velocity_covariance[8] = 0.01
            imu.linear_acceleration_covariance[0] = 0.01
            imu.linear_acceleration_covariance[4] = 0.01
            imu.linear_acceleration_covariance[8] = 0.01

            self.imu_pub.publish(imu)

            if has_mag:
                mag = MagneticField()
                mag.header.stamp = now_msg
                mag.header.frame_id = 'imu_link'

                # sensor_msgs/MagneticField uses tesla. Arduino sends microtesla.
                mag.magnetic_field.x = mag_x_ut * 0.000001
                mag.magnetic_field.y = mag_y_ut * 0.000001
                mag.magnetic_field.z = mag_z_ut * 0.000001
                mag.magnetic_field_covariance[0] = 1.0e-12
                mag.magnetic_field_covariance[4] = 1.0e-12
                mag.magnetic_field_covariance[8] = 1.0e-12

                self.mag_pub.publish(mag)
        except Exception as e:
            self.get_logger().warn('IMU parse error: %s / line=%s' % (str(e), line))

    def process_encoder_line(self, line):
        try:
            parts = line.split(',')
            if len(parts) < 3:
                self.get_logger().warn('Invalid ENC line: %s' % line)
                return

            self.left_encoder = int(parts[1])
            self.right_encoder = -int(parts[2])
        except Exception as e:
            self.get_logger().warn('ENC parse error: %s / line=%s' % (str(e), line))

    def publish_odom(self):
        now = self.get_clock().now()
        dt = (now - self.last_odom_time).nanoseconds / 1000000000.0
        if dt <= 0.0:
            dt = 0.05
        self.last_odom_time = now

        delta_left = self.left_encoder - self.prev_left_encoder
        delta_right = self.right_encoder - self.prev_right_encoder
        self.prev_left_encoder = self.left_encoder
        self.prev_right_encoder = self.right_encoder

        left_dist = float(delta_left) / self.pulses_per_meter
        right_dist = float(delta_right) / self.pulses_per_meter
        avg_dist = (left_dist + right_dist) / 2.0
        delta_theta = (right_dist - left_dist) / self.base_width

        self.x = self.x + avg_dist * math.cos(self.theta + delta_theta / 2.0)
        self.y = self.y + avg_dist * math.sin(self.theta + delta_theta / 2.0)
        self.theta = self.theta + delta_theta

        q = self.quaternion_from_euler(0.0, 0.0, self.theta)

        odom = Odometry()
        odom.header.stamp = now.to_msg()
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation = q
        odom.twist.twist.linear.x = avg_dist / dt
        odom.twist.twist.angular.z = delta_theta / dt

        odom.pose.covariance[0] = 0.001
        odom.pose.covariance[7] = 0.001
        odom.pose.covariance[35] = 0.001
        odom.twist.covariance[0] = 0.001
        odom.twist.covariance[7] = 0.001
        odom.twist.covariance[35] = 0.001

        self.odom_pub.publish(odom)

        t = TransformStamped()
        t.header.stamp = now.to_msg()
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_link'
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.translation.z = 0.0
        t.transform.rotation = q
        self.tf_broadcaster.sendTransform(t)

    def quaternion_from_euler(self, roll, pitch, yaw):
        q = Quaternion()
        cy = math.cos(yaw * 0.5)
        sy = math.sin(yaw * 0.5)
        cp = math.cos(pitch * 0.5)
        sp = math.sin(pitch * 0.5)
        cr = math.cos(roll * 0.5)
        sr = math.sin(roll * 0.5)

        q.w = cr * cp * cy + sr * sp * sy
        q.x = sr * cp * cy - cr * sp * sy
        q.y = cr * sp * cy + sr * cp * sy
        q.z = cr * cp * sy - sr * sp * cy
        return q


def main(args=None):
    rclpy.init(args=args)
    node = ArduinoSerialBridge()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
