"""启动 Z-LIO；默认接收两路带逐点时间的 PointCloud2 和主 IMU。"""

from launch import LaunchDescription, Substitution
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue


class BodyFrame(Substitution):
    def perform(self, context):
        if LaunchConfiguration('dual_profile').perform(context) == 'adaptive':
            return 'base_link'
        return LaunchConfiguration('body_frame').perform(context)


def generate_launch_description():
    defaults = {
        'config': PathJoinSubstitution([FindPackageShare('zlio'), 'config', 'lio.yaml']),
        'input_type': 'pointcloud2',
        'dual_profile': 'legacy',
        'output_profile': 'debug',
        'lidar_topic': '/sensors/primary/points',
        'secondary_lidar_topic': '/sensors/secondary/points',
        'secondary_timeout': '0.25',
        'secondary_recovery_packets': '3',
        'imu_topic': '/livox/imu',
        'imu_acceleration_scale': '9.81',
        'point_time_field': 'offset_time',
        'point_time_scale': '1e-9',
        'point_time_absolute': 'false',
        'world_frame': 'odom',
        'body_frame': 'imu',
        'publish_tf': 'true',
        'use_sim_time': 'false',
        'wait_for_start': 'false',
        'reset_mode': 'cold',
        'coordinated_reset': 'false',
    }
    types = {
        'output_profile': str, 'secondary_timeout': float, 'secondary_recovery_packets': int,
        'imu_acceleration_scale': float, 'point_time_scale': float,
        'point_time_absolute': bool, 'publish_tf': bool, 'use_sim_time': bool,
        'wait_for_start': bool, 'coordinated_reset': bool,
    }
    parameters = {'config_file': LaunchConfiguration('config')}
    for name in defaults:
        if name == 'config':
            continue
        value = BodyFrame() if name == 'body_frame' else LaunchConfiguration(name)
        parameters[name] = ParameterValue(value, value_type=types[name]) if name in types else value
    return LaunchDescription([
        *(DeclareLaunchArgument(name, default_value=value) for name, value in defaults.items()),
        Node(package='zlio', executable='zlio_node', output='screen', parameters=[parameters]),
    ])
