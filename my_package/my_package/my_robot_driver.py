import rclpy
from geometry_msgs.msg import Twist
from std_msgs.msg import Float64 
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
        # self.__left_encoder = self.__robot.getDevice('left wheel sensor')
        # self.__left_encoder.enable(timestep)

        self.__target_twist = Twist()

        rclpy.init(args=None)
        self.__node = rclpy.create_node('my_webot_driver')
        self.__node.create_subscription(Twist, 'cmd_vel', self.__cmd_vel_callback, 1)
        
        # self.__encoder_pub = self.__node.create_publisher(Float64, 'left_wheel_encoder', 1)

    def __cmd_vel_callback(self, twist):
        self.__target_twist = twist

    def step(self):
        rclpy.spin_once(self.__node, timeout_sec=0)

        encoder_msg = Float64()
        # encoder_msg.data = self.__left_encoder.getValue()
        # self.__encoder_pub.publish(encoder_msg)

        forward_speed = self.__target_twist.linear.x
        angular_speed = self.__target_twist.angular.z
        command_motor_left = (forward_speed - angular_speed * HALF_DISTANCE_BETWEEN_WHEELS) / WHEEL_RADIUS
        command_motor_right = (forward_speed + angular_speed * HALF_DISTANCE_BETWEEN_WHEELS) / WHEEL_RADIUS
        self.__left_motor.setVelocity(command_motor_left)
        self.__right_motor.setVelocity(command_motor_right)
