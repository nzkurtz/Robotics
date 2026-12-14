from launch import LaunchDescription
from launch.actions import EmitEvent, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch_ros.actions import Node

# The hoop is looked for only straight ahead of the robot. Robot-forward is the
# lidar's 180 deg direction; the sector is +/- 10 deg around it.
FORWARD_SECTOR = {'sector_center_deg': 180.0, 'sector_half_width_deg': 10.0}


def generate_launch_description():
    calibrate = Node(package='hoop_shooter', executable='calibrate_node', output='screen')
    return LaunchDescription([
        Node(package='closest_point', executable='closest_point_node',
             parameters=[{'publish_rate': 10.0, **FORWARD_SECTOR}],
             arguments=['--ros-args', '--log-level', 'closest_point:=warn']),
        calibrate,
        RegisterEventHandler(OnProcessExit(target_action=calibrate,
                                           on_exit=[EmitEvent(event=Shutdown())])),
    ])
