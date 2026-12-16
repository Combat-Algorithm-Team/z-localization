import json
from ament_index_python.packages import get_package_share_directory
from pathlib import Path
from launch import LaunchDescription
from launch.actions import OpaqueFunction
from launch_ros.actions import Node


def require_ptp(context):
    # Same readiness marker as the NUC clock manager. Do not start another clock service.
    if not Path('/tmp/combat27-ptp.ready').is_file():
        raise RuntimeError('PTP is not ready; refusing to start the physical MID-360 driver')
    return []


def generate_launch_description():
    cfg=Path(get_package_share_directory('zlio')) / 'config'
    actions=[
        OpaqueFunction(function=require_ptp),
        Node(package='livox_ros_driver2',executable='livox_ros_driver2_node',name='livox_lidar_publisher',output='screen',parameters=[{
            'xfer_format':1,'multi_topic':1,'data_src':0,'publish_freq':10.0,'output_data_type':0,
            'frame_id':'livox_frame','user_config_path':str(cfg/'MID360.json'),'cmdline_input_bd_code':'livox0000000001'}],
            remappings=[('/livox/lidar_192_168_1_109','/sensors/primary/custom'),
                        ('/livox/lidar_192_168_1_123','/sensors/secondary/custom'),
                        ('/livox/imu_192_168_1_109','/sensors/primary/imu'),
                        ('/livox/imu_192_168_1_123','/sensors/secondary/imu')]),
        Node(package='zlio',executable='livox_dual_adapter',output='screen',
             parameters=[{'sensor_time_offset_ns':-37000000000}])]
    for ext in json.loads((cfg/'extrinsics.json').read_text()):
        xyz=ext['translation'];q=ext['rotation_xyzw']
        args=['--x',str(xyz[0]),'--y',str(xyz[1]),'--z',str(xyz[2]),
              '--qx',str(q[0]),'--qy',str(q[1]),'--qz',str(q[2]),'--qw',str(q[3]),
              '--frame-id',ext['parent'],'--child-frame-id',ext['child']]
        actions.append(Node(package='tf2_ros',executable='static_transform_publisher',
                            name='static_'+ext['child'],arguments=args,output='screen'))
    return LaunchDescription(actions)
