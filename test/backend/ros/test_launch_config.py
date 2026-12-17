"""验证配置继承、参数覆盖及启动错误处理。"""

import importlib.util
from pathlib import Path

import pytest

_spec = importlib.util.spec_from_file_location(
    'backend_launch', Path(__file__).resolve().parents[3] / 'launch/backend.launch.py')
backend_launch = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(backend_launch)


@pytest.mark.parametrize('text, expected',
                         [('true', True), ('OFF', False), ('1', True), ('0', False)])
def test_boolean_values(text, expected):
    """核对启动布尔值的受支持文本形式。"""
    assert backend_launch.launch_bool(text) is expected


def test_invalid_boolean_is_not_silently_true():
    """未知布尔文本应显式报错。"""
    with pytest.raises(ValueError):
        backend_launch.launch_bool('maybe')


def test_relative_inheritance_merges_leaves_without_losing_siblings(tmp_path):
    """相对父配置按叶项合并，子项覆盖后保留父配置的其他字段。"""
    (tmp_path / 'base.yaml').write_text('graph: {lag: 30, noise: 0.1}\n', encoding='utf-8')
    (tmp_path / 'child.yaml').write_text('extends: base.yaml\ngraph: {lag: 10}\n', encoding='utf-8')
    result = backend_launch.load_params(tmp_path / 'child.yaml')
    assert result == {'graph': {'lag': 10, 'noise': .1}}


def test_cycle_and_nonmapping_are_rejected(tmp_path):
    """拒绝循环继承和根节点类型无效的 YAML。"""
    (tmp_path / 'a.yaml').write_text('extends: b.yaml\n', encoding='utf-8')
    (tmp_path / 'b.yaml').write_text('extends: a.yaml\n', encoding='utf-8')
    with pytest.raises(ValueError):
        backend_launch.load_params(tmp_path / 'a.yaml')
    (tmp_path / 'list.yaml').write_text('[1, 2, 3]\n', encoding='utf-8')
    with pytest.raises(ValueError):
        backend_launch.load_params(tmp_path / 'list.yaml')


def launch_actions(config, **overrides):
    """解析声明与覆盖参数，执行生产启动入口并返回生成的动作。"""
    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument, OpaqueFunction

    context = LaunchContext()
    context.launch_configurations.update({'config_file': str(config), **overrides})
    description = backend_launch.generate_launch_description()
    for action in description.entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    setup = next(action for action in description.entities if isinstance(action, OpaqueFunction))
    return context, setup.execute(context)


@pytest.mark.parametrize('overrides', [
    {'mode': 'unknown'}, {'mode': 'localization', 'prior_map': 'missing'},
    {'mode': 'mapping', 'rviz': 'perhaps'},
    {'output_profile': 'typo'}, {'output_profile': 'navigation', 'rviz': 'true'},
])
def test_invalid_launch_mode_map_or_switch_fails_before_process_creation(tmp_path, overrides):
    """非法模式、地图路径或开关应在创建进程前失败。"""
    config = tmp_path / 'configuration.yaml'
    config.write_text('{}\n', encoding='utf-8')
    overrides = dict(overrides)
    if 'prior_map' in overrides:
        overrides['prior_map'] = str(tmp_path / 'missing_map')
    with pytest.raises(ValueError):
        launch_actions(config, **overrides)


def test_localization_visualization_selects_backend_and_rviz_actions(tmp_path):
    """先验定位启用可视化时生成后端与 RViz 两个节点动作。"""
    from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
    from launch_ros.actions import Node

    config = tmp_path / 'configuration.yaml'
    config.write_text('{}\n', encoding='utf-8')
    context, actions = launch_actions(
        config, mode='localization', prior_map=str(tmp_path), rviz='true')
    assert len(actions) == 2
    assert all(isinstance(action, Node) for action in actions)
    executables = [perform_substitutions(context, normalize_to_list_of_substitutions(
        action.node_executable)) for action in actions]
    assert executables == ['backend_node', 'rviz2']


def test_dual_profiles_do_not_reuse_a_legacy_prior_or_enable_uwb(tmp_path):
    params = {'prior_map': {'enabled': True, 'directory': '/old'}, 'uwb': {'enabled': True}}
    backend_launch.apply_dual_profile(params, 'legacy', '')
    assert params['prior_map']['enabled'] and params['uwb']['enabled']
    backend_launch.apply_dual_profile(params, 'mapping', '')
    assert params['prior_map'] == {'enabled': False, 'directory': ''}
    assert params['loop']['enabled'] and params['trajectory']['save_on_shutdown']
    assert not params['uwb']['enabled'] and params['graph']['fixed_lag_seconds'] == 0
    with pytest.raises(ValueError):
        backend_launch.apply_dual_profile(params, 'race', str(tmp_path))
    (tmp_path / 'keyframes.txt').touch()
    (tmp_path / 'clouds').mkdir()
    backend_launch.apply_dual_profile(params, 'race', str(tmp_path))
    assert params['prior_map'] == {'enabled': True, 'directory': str(tmp_path)}
    assert not params['loop']['enabled'] and not params['trajectory']['save_on_shutdown']
    assert params['tracking']['correction_period'] == .15
    assert params['trajectory']['keyframe']['max_interval'] == .15
    assert params['graph']['fixed_lag_seconds'] == 0.
    assert not params['recovery']['automatic_when_lost']
    assert params['recovery']['suspect_search_radius'] == 3.0


@pytest.mark.parametrize('profile', ['race', 'typo'])
def test_dual_invalid_profile_or_missing_explicit_prior_aborts_launch(tmp_path, profile):
    config = tmp_path / 'configuration.yaml'
    config.write_text('{}\n', encoding='utf-8')
    with pytest.raises(ValueError):
        launch_actions(config, dual_profile=profile)


def test_adaptive_chooses_a_single_authority(tmp_path):
    p = {}
    backend_launch.apply_dual_profile(p, 'adaptive', '')
    assert p['adaptive']['enabled'] and not p['prior_map']['enabled']
    assert p['loop']['enabled'] and not p['trajectory']['save_on_shutdown']
    assert p['recovery']['confirmations'] == 2
    (tmp_path / 'keyframes.txt').touch()
    (tmp_path / 'clouds').mkdir()
    p = {}
    backend_launch.apply_dual_profile(p, 'adaptive', str(tmp_path))
    assert not p['adaptive']['enabled'] and not p['loop']['enabled']
    assert p['prior_map']['enabled'] and p['recovery']['require_hint']
    assert p['recovery']['terminal_translation'] == .4


@pytest.mark.parametrize('enabled', [True, False])
def test_startup_uwb_has_one_body_output_and_no_continuous_factors(enabled):
    p = {'uwb': {'enabled': True, 'use_z': True}, 'common': {'body': {'offset': {'x': 10.}}}}
    backend_launch.apply_dual_profile(p, 'adaptive', '', enabled)
    assert p['startup_uwb']['enabled'] is enabled
    assert not p['uwb']['enabled'] and not p['uwb']['use_z']
    assert not p['output']['legacy']['publish_tf']
    assert p['common']['sensor_frame'] == p['common']['body']['frame'] == 'base_link'
    assert p['common']['body']['offset']['x'] == 0.
    for profile, prior in [('legacy', ''), ('mapping', ''), ('adaptive', '/prior')]:
        with pytest.raises(ValueError):
            backend_launch.apply_dual_profile({}, profile, prior, True)
