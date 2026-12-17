"""统一启动 Z-LIO 双雷达前端、定位后端及可选的 Livox 驱动。"""

from launch import LaunchDescription, Substitution
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


class ProfileConfig(Substitution):
    def __init__(self, legacy, adaptive):
        super().__init__()
        self.names = legacy, adaptive

    def perform(self, context):
        return self.names[LaunchConfiguration('dual_profile').perform(context) == 'adaptive']


class DefaultOutput(Substitution):
    def perform(self, context):
        # Preserve existing diagnostic launches including explicit RViz and prior maps.
        args = context.launch_configurations
        if (args['dual_profile'] == 'adaptive' and not args['prior_map']
                and args['rviz'].lower() in ('false', '0', 'off', 'no')):
            return 'navigation'
        return 'debug'


class FrontendProfile(Substitution):
    def perform(self, context):
        profile = LaunchConfiguration('dual_profile').perform(context)
        prior = LaunchConfiguration('prior_map').perform(context)
        return 'race' if profile == 'adaptive' and prior else profile


class FrontendBody(Substitution):
    def perform(self, context):
        if LaunchConfiguration('dual_profile').perform(context) == 'adaptive':
            return 'base_link'
        return LaunchConfiguration('body_frame').perform(context)


def generate_launch_description():
    """声明公共入口参数，并分别传给前端和后端启动文件。"""
    frontend = FindPackageShare('zlio')
    backend = FindPackageShare('zlio')
    defaults = {
        'dual_profile': 'adaptive',
        'frontend_config': PathJoinSubstitution([
            frontend, 'config', ProfileConfig('lio.yaml', 'lio_tmnt.yaml')]),
        'backend_config': PathJoinSubstitution([
            backend, 'config', ProfileConfig('backend.yaml', 'backend_rm_adaptive.yaml')]),
        'driver': 'false',
        'use_uwb': 'false',
        'input_type': 'pointcloud2',
        'lidar_topic': '/sensors/primary/points',
        'secondary_lidar_topic': '/sensors/secondary/points',
        'secondary_timeout': '0.25',
        'secondary_recovery_packets': '3',
        'point_time_field': 'offset_time',
        'point_time_scale': '1e-9',
        'point_time_absolute': 'false',
        'world_frame': 'odom',
        'body_frame': 'imu',
        'publish_tf': 'true',
        'imu_topic': '/livox/imu',
        'imu_acceleration_scale': '9.81',
        'use_sim_time': 'false',
        'wait_for_start': 'false',
        'reset_mode': 'cold',
        # 运行期输入中断由后端协调前端换代。
        'coordinated_reset': 'true',
        'mode': 'mapping',
        'prior_map': '',
        'rviz': 'false',
        'output_profile': DefaultOutput(),
    }
    args = {key: LaunchConfiguration(key) for key in defaults}
    return LaunchDescription(
        [
            *(DeclareLaunchArgument(key, default_value=value) for key, value in defaults.items()),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution([frontend, 'launch', 'sensors.launch.py'])
                ),
                condition=IfCondition(args['driver'])
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution([frontend, 'launch', 'lio.launch.py'])
                ),
                launch_arguments={
                    'config': args['frontend_config'],
                    'dual_profile': FrontendProfile(),
                    'body_frame': FrontendBody(),
                    **{
                        key: args[key]
                        for key in (
                            'output_profile',
                            'input_type',
                            'lidar_topic',
                            'secondary_lidar_topic',
                            'point_time_field',
                            'point_time_scale',
                            'point_time_absolute',
                            'world_frame',
                            'secondary_timeout',
                            'secondary_recovery_packets',
                            'publish_tf',
                            'imu_topic',
                            'imu_acceleration_scale',
                            'use_sim_time',
                            'wait_for_start',
                            'reset_mode',
                            'coordinated_reset'
                        )
                    }
                }.items()
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution([backend, 'launch', 'backend.launch.py'])
                ),
                launch_arguments={
                    'config_file': args['backend_config'],
                    **{key: args[key] for key in ('use_sim_time', 'mode', 'prior_map', 'rviz', 'dual_profile', 'use_uwb', 'output_profile')}
                }.items()
            )
        ]
    )
