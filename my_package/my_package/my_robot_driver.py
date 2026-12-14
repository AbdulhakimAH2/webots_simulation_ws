import rclpy
import math

from geometry_msgs.msg import Twist, TransformStamped
from std_msgs.msg import Float64
from nav_msgs.msg import Odometry
from tf2_ros import TransformBroadcaster


HALF_DISTANCE_BETWEEN_WHEELS = 0.045
WHEEL_RADIUS = 0.025


class MyRobotDriver:

    def init(self, webots_node, properties):
        self.__robot = webots_node.robot

        self.__left_motor = self.__robot.getDevice('left wheel motor')
        self.__right_motor = self.__robot.getDevice('right wheel motor')

        self.__left_motor.setPosition(float('inf'))
        self.__left_motor.setVelocity(0)

        self.__right_motor.setPosition(float('inf'))
        self.__right_motor.setVelocity(0)

        timestep = int(self.__robot.getBasicTimeStep())
        self.__dt = timestep / 1000.0

        # Wheel encoders
        self.__left_encoder = self.__robot.getDevice('left wheel sensor')
        self.__right_encoder = self.__robot.getDevice('right wheel sensor')

        self.__left_encoder.enable(timestep)
        self.__right_encoder.enable(timestep)

        self.__last_left = None
        self.__last_right = None

        # Robot position
        self.__x = 0.0
        self.__y = 0.0
        self.__theta = 0.0

        self.__target_twist = Twist()

        rclpy.init(args=None)
        self.__node = rclpy.create_node('my_webot_driver')

        self.__node.create_subscription(
            Twist, 'cmd_vel', self.__cmd_vel_callback, 1
        )

        # Encoder publishers
        self.__left_encoder_pub = self.__node.create_publisher(
            Float64, '/left_wheel_encoder', 10
        )

        self.__right_encoder_pub = self.__node.create_publisher(
            Float64, '/right_wheel_encoder', 10
        )

        # Odometry publisher
        self.__odom_pub = self.__node.create_publisher(
            Odometry, '/odom', 10
        )

        # TF broadcaster
        self.__tf_broadcaster = TransformBroadcaster(self.__node)

    def __cmd_vel_callback(self, twist):
        self.__target_twist = twist

    def step(self):
        rclpy.spin_once(self.__node, timeout_sec=0)

        # Read encoder values
        left_position = self.__left_encoder.getValue()
        right_position = self.__right_encoder.getValue()

        # Publish encoder readings
        left_msg = Float64()
        left_msg.data = left_position
        self.__left_encoder_pub.publish(left_msg)

        right_msg = Float64()
        right_msg.data = right_position
        self.__right_encoder_pub.publish(right_msg)

        # Initialize previous encoder readings
        if self.__last_left is None:
            self.__last_left = left_position
            self.__last_right = right_position

        else:
            # Calculate wheel rotation
            delta_left = left_position - self.__last_left
            delta_right = right_position - self.__last_right

            self.__last_left = left_position
            self.__last_right = right_position

            # Calculate traveled distances
            distance_left = delta_left * WHEEL_RADIUS
            distance_right = delta_right * WHEEL_RADIUS

            distance = (distance_left + distance_right) / 2.0

            delta_theta = (
                distance_right - distance_left
            ) / (2.0 * HALF_DISTANCE_BETWEEN_WHEELS)

            # Update robot position
            self.__x += distance * math.cos(
                self.__theta + delta_theta / 2.0
            )

            self.__y += distance * math.sin(
                self.__theta + delta_theta / 2.0
            )

            self.__theta += delta_theta

            # Publish Odometry
            now = self.__node.get_clock().now().to_msg()

            odom = Odometry()
            odom.header.stamp = now
            odom.header.frame_id = 'odom'
            odom.child_frame_id = 'base_link'

            odom.pose.pose.position.x = self.__x
            odom.pose.pose.position.y = self.__y

            odom.pose.pose.orientation.z = math.sin(
                self.__theta / 2.0
            )
            odom.pose.pose.orientation.w = math.cos(
                self.__theta / 2.0
            )

            odom.twist.twist.linear.x = distance / self.__dt
            odom.twist.twist.angular.z = delta_theta / self.__dt

            self.__odom_pub.publish(odom)

            # Broadcast odom -> base_link
            transform = TransformStamped()
            transform.header.stamp = now
            transform.header.frame_id = 'odom'
            transform.child_frame_id = 'base_link'

            transform.transform.translation.x = self.__x
            transform.transform.translation.y = self.__y

            transform.transform.rotation.z = math.sin(
                self.__theta / 2.0
            )
            transform.transform.rotation.w = math.cos(
                self.__theta / 2.0
            )

            self.__tf_broadcaster.sendTransform(transform)

        # Original motor control (unchanged)
        forward_speed = self.__target_twist.linear.x
        angular_speed = self.__target_twist.angular.z

        command_motor_left = (
            forward_speed - angular_speed * HALF_DISTANCE_BETWEEN_WHEELS
        ) / WHEEL_RADIUS

        command_motor_right = (
            forward_speed + angular_speed * HALF_DISTANCE_BETWEEN_WHEELS
        ) / WHEEL_RADIUS

        self.__left_motor.setVelocity(command_motor_left)
        self.__right_motor.setVelocity(command_motor_right)