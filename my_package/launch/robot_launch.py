import os
import launch
from launch_ros.actions import Node
from launch import LaunchDescription
from ament_index_python.packages import get_package_share_directory
from webots_ros2_driver.webots_launcher import WebotsLauncher
from webots_ros2_driver.webots_controller import WebotsController


def generate_launch_description():

    package_dir = get_package_share_directory('my_package')

    robot_description_path = os.path.join(
        package_dir, 'resource', 'my_robot.urdf'
    )

    rviz_config_path = os.path.join(
        package_dir, 'display.rviz'
    )

    webots = WebotsLauncher(
        world=os.path.join(package_dir, 'worlds', 'my_world.wbt')
    )

    my_robot_driver = WebotsController(
        robot_name='my_robot',
        parameters=[
            {'robot_description': robot_description_path},
        ]
    )

    lidar_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        arguments=[
            '0', '0', '0.06',
            '0', '0', '0',
            'base_link', 'lidar'
        ]
    )

    obstacle_avoider = Node(
        package='my_package',
        executable='obstacle_avoider',
        output='screen'
    )

    mapper = Node(
        package='my_package',
        executable='simple_mapper',
        output='screen'
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config_path],
        output='screen'
    )

    return LaunchDescription([
        webots,
        my_robot_driver,
        lidar_tf,
        obstacle_avoider,
        mapper,
        rviz,

        launch.actions.RegisterEventHandler(
            event_handler=launch.event_handlers.OnProcessExit(
                target_action=webots,
                on_exit=[
                    launch.actions.EmitEvent(
                        event=launch.events.Shutdown()
                    )
                ],
            )
        )
    ])