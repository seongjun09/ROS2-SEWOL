import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped, Twist
from tf2_ros import TransformBroadcaster
import serial
import math

WHEEL_RADIUS = 0.05
WHEEL_BASE = 0.20
ENCODER_PPR = 663
SERIAL_PORT = '/dev/ttyACM0'
SERIAL_BAUD = 115200
MAX_PWM = 255
MAX_LINEAR = 0.3
MAX_ANGULAR = 1.5


class OdomCmdVelBridge(Node):
    def __init__(self):
        super().__init__('odom_cmdvel_bridge')

        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.tf_broadcaster = TransformBroadcaster(self)
        self.cmd_vel_sub = self.create_subscription(
            Twist, '/cmd_vel', self.cmd_vel_callback, 10)

        self.ser = serial.Serial(SERIAL_PORT, SERIAL_BAUD, timeout=1)
        self.get_logger().info('Serial connected: ' + SERIAL_PORT)

        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        self.last_time = self.get_clock().now()

        self.timer = self.create_timer(0.01, self.timer_callback)

    def cmd_vel_callback(self, msg):
        linear = msg.linear.x
        angular = msg.angular.z

        left_speed = linear - (angular * WHEEL_BASE / 2.0)
        right_speed = linear + (angular * WHEEL_BASE / 2.0)

        left_pwm = int((left_speed / MAX_LINEAR) * MAX_PWM)
        right_pwm = int((right_speed / MAX_LINEAR) * MAX_PWM)

        left_pwm = max(-MAX_PWM, min(MAX_PWM, left_pwm))
        right_pwm = max(-MAX_PWM, min(MAX_PWM, right_pwm))

        cmd = str(left_pwm) + "," + str(right_pwm) + "\n"
        try:
            self.ser.write(cmd.encode('utf-8'))
        except Exception as e:
            self.get_logger().warn('Serial write error: ' + str(e))

    def timer_callback(self):
        if self.ser.in_waiting == 0:
            return
        try:
            line = self.ser.readline().decode('utf-8', errors='ignore').strip()
            if ',' not in line:
                return
            parts = line.split(',')
            if len(parts) != 2:
                return
            left_count = int(parts[0])
            right_count = int(parts[1])
        except Exception as e:
            self.get_logger().warn('Serial parse error: ' + str(e))
            return

        left_dist = (left_count / ENCODER_PPR) * 2 * math.pi * WHEEL_RADIUS
        right_dist = (right_count / ENCODER_PPR) * 2 * math.pi * WHEEL_RADIUS

        now = self.get_clock().now()
        dt = (now - self.last_time).nanoseconds / 1e9
        self.last_time = now

        delta_s = (right_dist + left_dist) / 2.0
        delta_theta = (right_dist - left_dist) / WHEEL_BASE

        self.x += delta_s * math.cos(self.theta + delta_theta / 2.0)
        self.y += delta_s * math.sin(self.theta + delta_theta / 2.0)
        self.theta += delta_theta

        vx = delta_s / dt if dt > 0 else 0.0
        wz = delta_theta / dt if dt > 0 else 0.0

        odom = Odometry()
        odom.header.stamp = now.to_msg()
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation.z = math.sin(self.theta / 2.0)
        odom.pose.pose.orientation.w = math.cos(self.theta / 2.0)
        odom.twist.twist.linear.x = vx
        odom.twist.twist.angular.z = wz
        self.odom_pub.publish(odom)

        tf = TransformStamped()
        tf.header.stamp = now.to_msg()
        tf.header.frame_id = 'odom'
        tf.child_frame_id = 'base_link'
        tf.transform.translation.x = self.x
        tf.transform.translation.y = self.y
        tf.transform.rotation.z = math.sin(self.theta / 2.0)
        tf.transform.rotation.w = math.cos(self.theta / 2.0)
        self.tf_broadcaster.sendTransform(tf)


def main(args=None):
    rclpy.init(args=args)
    node = OdomCmdVelBridge()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

