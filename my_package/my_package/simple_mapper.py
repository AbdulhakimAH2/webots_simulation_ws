# Copyright 1996-2023 Cyberbotics Ltd.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

from math import sin, cos, atan2
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import TransformStamped
from tf2_ros import StaticTransformBroadcaster, TransformListener, Buffer
from tf2_ros import LookupException, ConnectivityException, ExtrapolationException
from builtin_interfaces.msg import Time


WORLD_WIDTH = 3.0
WORLD_HEIGHT = 3.0
RESOLUTION = 0.01

WORLD_ORIGIN_X = -WORLD_WIDTH / 2.0
WORLD_ORIGIN_Y = -WORLD_HEIGHT / 2.0

MAP_WIDTH = int(WORLD_WIDTH / RESOLUTION)
MAP_HEIGHT = int(WORLD_HEIGHT / RESOLUTION)


class SimpleMapper(Node):

    def __init__(self, name):
        super().__init__(name)

        fill_map_param = self.declare_parameter('fill_map', True)

        self.map = [-1] * (MAP_WIDTH * MAP_HEIGHT)

        self.map_publisher = self.create_publisher(
            OccupancyGrid,
            '/map',
            qos_profile=QoSProfile(
                depth=1,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
                history=HistoryPolicy.KEEP_LAST,
            )
        )

        self.tf_publisher = StaticTransformBroadcaster(self)

        tf = TransformStamped()
        tf.header.stamp = self.get_clock().now().to_msg()
        tf.header.frame_id = 'map'
        tf.child_frame_id = 'odom'
        tf.transform.translation.x = 0.0
        tf.transform.translation.y = 0.0
        tf.transform.translation.z = 0.0

        self.tf_publisher.sendTransform(tf)

        if fill_map_param.value:
            self.tf_buffer = Buffer()
            self.tf_listener = TransformListener(self.tf_buffer, self)

            self.scanner_subscriber = self.create_subscription(
                LaserScan,
                '/scan',
                self.update_map,
                1
            )

        self.publish_map()
        self.create_timer(1.0, self.publish_map)

    def publish_map(self):

        msg = OccupancyGrid()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'

        msg.info.resolution = RESOLUTION
        msg.info.width = MAP_WIDTH
        msg.info.height = MAP_HEIGHT

        msg.info.origin.position.x = WORLD_ORIGIN_X
        msg.info.origin.position.y = WORLD_ORIGIN_Y

        msg.data = self.map

        self.map_publisher.publish(msg)

    def update_map(self, msg):

        try:
            tf = self.tf_buffer.lookup_transform(
                'odom',
                msg.header.frame_id,
                Time(sec=0, nanosec=0)
            )

            q = tf.transform.rotation

            laser_rotation = atan2(
                2.0 * (q.w * q.z + q.x * q.y),
                1.0 - 2.0 * (q.y * q.y + q.z * q.z)
            )

            laser_translation = tf.transform.translation

        except (
            LookupException,
            ConnectivityException,
            ExtrapolationException
        ) as e:

            self.get_logger().warning(
                f'No required transformation found: {e}'
            )
            return

        robot_x = int(
            (laser_translation.x - WORLD_ORIGIN_X) / RESOLUTION
        )

        robot_y = int(
            (laser_translation.y - WORLD_ORIGIN_Y) / RESOLUTION
        )

        if not self.is_inside_map(robot_x, robot_y):
            return

        laser_range_angle = msg.angle_min + laser_rotation

        for laser_range in msg.ranges:

            if msg.range_min < laser_range < msg.range_max:

                world_laser_x = (
                    laser_translation.x +
                    laser_range * cos(laser_range_angle)
                )

                world_laser_y = (
                    laser_translation.y +
                    laser_range * sin(laser_range_angle)
                )

                laser_x = int(
                    (world_laser_x - WORLD_ORIGIN_X) / RESOLUTION
                )

                laser_y = int(
                    (world_laser_y - WORLD_ORIGIN_Y) / RESOLUTION
                )

                if self.is_inside_map(laser_x, laser_y):

                    self.plot_bresenham_line(
                        robot_x, laser_x,
                        robot_y, laser_y
                    )

                    self.map[
                        laser_y * MAP_WIDTH + laser_x
                    ] = 100

            laser_range_angle += msg.angle_increment

    def is_inside_map(self, x, y):

        return (
            0 <= x < MAP_WIDTH and
            0 <= y < MAP_HEIGHT
        )

    def plot_bresenham_line(self, x0, x1, y0, y1):

        dx = abs(x1 - x0)
        sx = 1 if x0 < x1 else -1

        dy = -abs(y1 - y0)
        sy = 1 if y0 < y1 else -1

        err = dx + dy

        while True:

            if self.is_inside_map(x0, y0):
                self.map[y0 * MAP_WIDTH + x0] = 0

            if x0 == x1 and y0 == y1:
                break

            e2 = 2 * err

            if e2 >= dy:
                err += dy
                x0 += sx

            if e2 <= dx:
                err += dx
                y0 += sy


def main(args=None):

    rclpy.init(args=args)

    mapper = SimpleMapper('simple_mapper')

    rclpy.spin(mapper)

    mapper.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()