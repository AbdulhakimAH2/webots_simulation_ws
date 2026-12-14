import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Range


class ObstacleAvoider(Node):

    def __init__(self):
        super().__init__('obstacle_avoider')

        self.left_distance = 0.15
        self.right_distance = 0.15

        self.cmd_pub = self.create_publisher(
            Twist, '/cmd_vel', 10
        )

        self.left_sub = self.create_subscription(
            Range, '/left_sensor', self.left_callback, 10
        )

        self.right_sub = self.create_subscription(
            Range, '/right_sensor', self.right_callback, 10
        )

        self.timer = self.create_timer(0.1, self.avoid_obstacle)

    def left_callback(self, msg):
        self.left_distance = msg.range

    def right_callback(self, msg):
        self.right_distance = msg.range

    def avoid_obstacle(self):
        msg = Twist()

        threshold = 0.13

        if self.left_distance > threshold and self.right_distance > threshold:
            msg.linear.x = 0.08
            msg.angular.z = 0.0

        elif self.left_distance < self.right_distance:
            msg.linear.x = 0.04
            msg.angular.z = -1.0

        else:
            msg.linear.x = 0.04
            msg.angular.z = 1.0

        self.cmd_pub.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = ObstacleAvoider()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        stop = Twist()
        node.cmd_pub.publish(stop)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()