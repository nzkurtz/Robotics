from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

# The hoop is looked for only straight ahead of the robot. Robot-forward is the
# lidar's 180 deg direction; the sector is +/- 10 deg around it.
FORWARD_SECTOR = {'sector_center_deg': 180.0, 'sector_half_width_deg': 10.0}


def generate_launch_description():
    params = PathJoinSubstitution([FindPackageShare('hoop_shooter'), 'config', 'hoop_shooter.yaml'])

    def flag(name):
        return ParameterValue(LaunchConfiguration(name), value_type=bool)

    return LaunchDescription([
        DeclareLaunchArgument('dry_run', default_value='false',
                              description='navigate but do not launch the ball'),
        DeclareLaunchArgument('allow_motion', default_value='true',
                              description='false = never drive the wheels'),
        DeclareLaunchArgument('auto_start', default_value='true',
                              description='false = wait for the hoop_shooter/start service'),
        # Hoop detection: the existing Slamtec lidar node (closest object = hoop).
        Node(package='closest_point', executable='closest_point_node',
             parameters=[{'publish_rate': 10.0, **FORWARD_SECTOR}],
             arguments=['--ros-args', '--log-level', 'closest_point:=warn']),
        # Drive motors: simple open-loop motor commands.
        Node(package='hoop_shooter', executable='motors_node', parameters=[params]),
        # Ball launcher servo.
        Node(package='hoop_shooter', executable='launcher_node', parameters=[params],
             output='screen'),
        # Drive straight to the shooting distance, then shoot.
        Node(package='hoop_shooter', executable='shooter_node', output='screen',
             parameters=[params, {'dry_run': flag('dry_run'),
                                  'allow_motion': flag('allow_motion'),
                                  'auto_start': flag('auto_start')}]),
    ])
