"""启动定位后端，并应用配置、地图和可视化选项。"""

import os
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


# 解析启动参数中的布尔值并拒绝非法输入。
def launch_bool(value):
    if str(value).lower() not in ('true', 'false', '1', '0', 'yes', 'no', 'on', 'off'):
        raise ValueError(f'Invalid boolean: {value}')
    return str(value).lower() in ('true', '1', 'yes', 'on')


# 递归合并配置映射，以覆盖值替换对应叶参数。
def merge(base, overrides):
    for key, value in overrides.items():
        if isinstance(value, dict) and isinstance(base.get(key), dict):
            merge(base[key], value)
        else:
            base[key] = value
    return base


# 读取单父继承配置并检查循环引用。
def load_params(path, ancestors=()):
    path = Path(path).resolve()
    if path in ancestors:
        raise ValueError(f'Configuration inheritance cycle: {path}')
    with path.open(encoding='utf-8') as stream:
        params = yaml.safe_load(stream) or {}
    if not isinstance(params, dict):
        raise ValueError(f'Configuration must be a mapping: {path}')
    parent = params.pop('extends', None)
    if parent:
        params = merge(load_params(path.parent / parent, ancestors=(*ancestors, path)), params)
    return params


def apply_dual_profile(params, profile, prior_map, use_uwb=False):
    """Explicit dual profiles take precedence over the legacy mode argument."""
    if use_uwb and (profile != 'adaptive' or prior_map):
        raise ValueError('use_uwb requires dual_profile:=adaptive with no prior_map')
    if profile == 'legacy':
        return
    if profile not in ('mapping', 'race', 'adaptive'):
        raise ValueError('dual_profile must be legacy, mapping, adaptive or race')
    adaptive = profile == 'adaptive'
    race = profile == 'race' or (adaptive and bool(prior_map))
    params.setdefault('adaptive', {})['enabled'] = adaptive and not race
    if race:
        directory = Path(prior_map)
        if not directory.is_absolute() or not (directory / 'keyframes.txt').is_file() or not (
                directory / 'clouds').is_dir():
            raise ValueError('race requires prior_map:=/absolute/map_bundle with keyframes and clouds')
    params.setdefault('prior_map', {}).update(enabled=race, directory=prior_map if race else '')
    params.setdefault('loop', {})['enabled'] = not race
    # Keep the upstream full graph: the 30 s marginalization trial did not finish.
    params.setdefault('graph', {})['fixed_lag_seconds'] = 0.0
    params.setdefault('uwb', {})['enabled'] = False
    params.setdefault('startup_uwb', {})['enabled'] = use_uwb
    if adaptive:
        # The frontend already transports the pose, twist and cloud to the pivot.
        # Never apply the legacy IMU -> body extrinsic a second time.
        params.setdefault('common', {}).update(
            sensor_frame='base_link', input_cloud_in_local_frame=True,
            body=dict(frame='base_link',
                      offset=dict(x=0., y=0., z=0.),
                      rotation=dict(roll_deg=0., pitch_deg=0., yaw_deg=0.)))
        params.setdefault('output', {}).setdefault('legacy', {})['publish_tf'] = False
        params['uwb'].update(use_z=False, estimate_zero_pose_online=False,
                             estimate_time_offset_online=False)
    trajectory = params.setdefault('trajectory', {})
    trajectory['save_on_shutdown'] = not race and not adaptive
    if race or adaptive:
        # A repeated wrong descriptor vote is still wrong on a symmetric field.
        hint = params.setdefault('startup_hint', {})
        hint.setdefault('max_translation', 1.0)
        hint.setdefault('max_rotation_deg', 20.0)
        tracking = params.setdefault('tracking', {})
        tracking.setdefault('static_radius', 0.45)
        tracking['max_translation_correction'] = min(tracking.get('max_translation_correction', .4), .4)
        tracking['max_rotation_correction_deg'] = min(tracking.get('max_rotation_correction_deg', 8.), 8.)
        # The two bags have different sensor mounts. Do not treat correlated
        # planes in the reference atlas as millimetric independent evidence.
        reg = params.setdefault('registration', {})
        reg['voxel_resolution'] = min(reg.get('voxel_resolution', .20), .20)
        reg['huber_delta'] = min(reg.get('huber_delta', .12), .12)
        reg['measurement_translation_std_floor'] = max(reg.get('measurement_translation_std_floor', 0.), .02)
        reg['measurement_rotation_std_floor_deg'] = max(reg.get('measurement_rotation_std_floor_deg', 0.), .2)
        recovery = params.setdefault('recovery', {})
        recovery.update(suspect_search_radius=3.0, automatic_when_lost=False)
        for name, default in dict(require_hint=race, confirmations=2, terminal_translation=0.40,
                                  terminal_rotation_deg=8., ambiguity_margin=.08).items():
            recovery.setdefault(name, default)
        recovery.setdefault('source', {}).update(min_frames=5, max_frames=8, max_time=1.0)
        params.setdefault('tracking', {})['correction_period'] = 0.15
        if race:
            trajectory.setdefault('keyframe', {})['max_interval'] = 0.15


# 声明启动参数并构造节点启动描述。
def generate_launch_description():
    share = get_package_share_directory('zlio')
    defaults = {
        'config_file': os.path.join(share, 'config', 'backend.yaml'),
        'use_sim_time': 'false',
        'rviz': 'false',
        'dual_profile': 'legacy',
        'output_profile': 'debug',
        'use_uwb': 'false',
        'mode': 'config',
        'prior_map': ''
    }

    # 解析启动上下文，生成后端与可视化组件动作。
    def setup(context):
        args = {key: LaunchConfiguration(key).perform(context) for key in defaults}
        params = load_params(args['config_file'])
        if args['output_profile'] not in ('navigation', 'debug', 'calibration'):
            raise ValueError('output_profile must be navigation, debug or calibration')
        if launch_bool(args['rviz']) and args['output_profile'] != 'debug':
            raise ValueError('rviz requires output_profile:=debug')
        params['output_profile'] = args['output_profile']
        # DOGMap consumes current rays. Even an all-topic recorder must not
        # cause the delayed submap to be transformed again in navigation.
        if args['output_profile'] == 'navigation':
            params.setdefault('output', {}).setdefault('world_cloud', {})['enabled'] = False
        if args['mode'] not in ('config', 'mapping', 'localization'):
            raise ValueError('mode must be config, mapping or localization')
        if args['mode'] != 'config':
            params.setdefault('prior_map', {})['enabled'] = args['mode'] == 'localization'
        if args['prior_map']:
            params.setdefault('prior_map', {})['directory'] = args['prior_map']
        apply_dual_profile(params, args['dual_profile'], args['prior_map'], launch_bool(args['use_uwb']))
        prior = bool(params.get('prior_map', {}).get('enabled', False))
        if prior and (not Path(params['prior_map'].get('directory', '')).is_dir()):
            raise ValueError(
                'Prior map does not exist; set prior_map:=/absolute/map or mode:=mapping'
            )
        if launch_bool(args['rviz']):
            params.setdefault('visualization', {}).update(
                enabled=True,
                publish_prior_map=prior,
                publish_runtime_map=not prior,
                publish_map_axes=True,
                publish_paths=True,
                publish_debug_registration=True
            )
        actions = [
            Node(
                package='zlio',
                executable='backend_node',
                name='backend_node',
                output='screen',
                parameters=[params, {'use_sim_time': launch_bool(args['use_sim_time'])}]
            )
        ]
        if launch_bool(args['rviz']):
            actions.append(
                Node(
                    package='rviz2',
                    executable='rviz2',
                    name='backend_rviz',
                    parameters=[{'use_sim_time': launch_bool(args['use_sim_time'])}],
                    arguments=['-d', os.path.join(share, 'rviz', 'backend.rviz')],
                    remappings=[
                        (
                            '/backend_node/rviz_map',
                            '/backend_node/prior_map' if prior else '/backend_node/runtime_map'
                        )
                    ]
                )
            )
        return actions

    return LaunchDescription(
        [
            *(DeclareLaunchArgument(key, default_value=value) for key, value in defaults.items()),
            OpaqueFunction(function=setup)
        ]
    )
