"""真实双源输入经过 15 维前端、局部滑窗和上游后端后可停车保存。"""

import atexit
from contextlib import ExitStack
import json
import math
import os
from pathlib import Path
import struct
import tempfile
import time
import unittest

from domain_coordinator import domain_id
import launch
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing
import launch_testing.actions
import launch_testing.asserts
from localization_interfaces.msg import FrontendFrame
from nav_msgs.msg import Odometry
import rclpy
from sensor_msgs.msg import Imu, PointCloud2, PointField
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage
import yaml

_resources = ExitStack()
atexit.register(_resources.close)


def generate_test_description():
    os.environ['ROS_DOMAIN_ID'] = str(_resources.enter_context(domain_id()))
    os.environ['ROS_LOCALHOST_ONLY'] = '1'
    root = Path(_resources.enter_context(tempfile.TemporaryDirectory(prefix='zlio-dual-')))
    os.environ['ROS_LOG_DIR'] = str(root / 'logs')
    backend = root / 'backend.yaml'
    backend.write_text(yaml.safe_dump({
        'common.frontend': 'zlio', 'common.odom_frame': 'odom',
        'common.input_cloud_in_local_frame': True,
        'uwb.enabled': False, 'loop.enabled': False,
        'trajectory.save_directory': str(root / 'map'),
        'trajectory.save_on_shutdown': False,
        'trajectory.keyframe.min_interval': 0.0,
        # Retain every submap, including the fractional tail shorter than the default keyframe interval.
        'trajectory.keyframe.max_interval': .001,
        'graph.fixed_lag_seconds': 0.0,
        'visualization.enabled': False,
    }))
    repo = Path(__file__).resolve().parents[3]
    system = IncludeLaunchDescription(PythonLaunchDescriptionSource(
        str(repo / 'src/bringup/launch/bringup.launch.py')), launch_arguments={
            'frontend_config': str(repo / 'config/lio.yaml'),
            'backend_config': str(backend), 'rviz': 'false',
            'lidar_topic': '/test/primary', 'secondary_lidar_topic': '/test/secondary',
            'imu_topic': '/test/imu', 'imu_acceleration_scale': '1.0',
        }.items())
    return launch.LaunchDescription([system, launch_testing.actions.ReadyToTest()]), {'root': root}


def set_stamp(stamp, ns):
    stamp.sec, stamp.nanosec = divmod(ns, 1_000_000_000)


def room_cloud():
    points = []
    for i in range(-20, 21):
        for j in range(-20, 21):
            u, v = .1 * i, .1 * j
            points.extend(((4., u, v), (u, 4., v), (u, v, -2.)))
    cloud = PointCloud2(height=1, width=len(points), point_step=16,
                        row_step=16 * len(points), is_dense=True)
    cloud.fields = [PointField(name=name, offset=4 * i, count=1,
                              datatype=PointField.FLOAT32 if i < 3 else PointField.UINT32)
                    for i, name in enumerate(('x', 'y', 'z', 'offset_time'))]
    cloud.data = b''.join(struct.pack('<fffI', *point, (i + 1) * 100_000_000 // len(points))
                          for i, point in enumerate(points))
    return cloud


class TestDualPipeline(unittest.TestCase):
    def wait_until(self, predicate, timeout=45):
        deadline = time.monotonic() + timeout
        while not predicate() and time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=.02)
        self.assertTrue(predicate(), 'dual pipeline did not reach the required state')

    def call(self, name):
        client = self.node.create_client(Trigger, name)
        try:
            self.assertTrue(client.wait_for_service(timeout_sec=10), name)
            future = client.call_async(Trigger.Request())
            rclpy.spin_until_future_complete(self.node, future, timeout_sec=45)
            self.assertTrue(future.done(), name)
            self.assertTrue(future.result().success, future.result().message)
        finally:
            self.node.destroy_client(client)

    def test_both_lidars_reach_global_mapping_and_tail_save(self, root):
        rclpy.init()
        self.addCleanup(rclpy.shutdown)
        self.node = rclpy.create_node('dual_pipeline_observer')
        self.addCleanup(self.node.destroy_node)
        imus = self.node.create_publisher(Imu, '/test/imu', 100)
        primary = self.node.create_publisher(PointCloud2, '/test/primary', 100)
        secondary = self.node.create_publisher(PointCloud2, '/test/secondary', 100)
        fronts, smooths, frames, global_odom, map_tfs = [], [], [], [], []
        self.node.create_subscription(String, '/tdt_duet/status',
                                      lambda m: fronts.append(json.loads(m.data)), 100)
        self.node.create_subscription(String, '/tdt_duet/smoother_status',
                                      lambda m: smooths.append(json.loads(m.data)), 100)
        self.node.create_subscription(FrontendFrame, '/frontend/frame', frames.append, 100)
        self.node.create_subscription(Odometry, '/localization/odometry', global_odom.append, 100)
        self.node.create_subscription(TFMessage, '/tf',
            lambda m: map_tfs.extend(t for t in m.transforms
                                    if t.header.frame_id == 'map' and t.child_frame_id == 'odom'), 100)
        self.wait_until(lambda: all(p.get_subscription_count() for p in (imus, primary, secondary)), 15)
        cloud = room_cloud()
        step = 0

        def publish():
            nonlocal step
            step += 1
            timestamp = 1_000_000_000 + step * 10_000_000
            imu = Imu()
            set_stamp(imu.header.stamp, timestamp)
            imu.linear_acceleration.z = 9.81
            imus.publish(imu)
            if step % 10 == 0:
                set_stamp(cloud.header.stamp, timestamp - 100_000_000)
                primary.publish(cloud)
                secondary.publish(cloud)
            if step == 900:
                timer.cancel()

        timer = self.node.create_timer(.01, publish)
        try:
            self.wait_until(lambda: step == 900, 30)
        finally:
            self.node.destroy_timer(timer)
        self.wait_until(lambda: frames and global_odom and any(s['submap_points'] > 0 for s in smooths))
        self.assertTrue(fronts)
        self.assertTrue(all(s['state_dimension'] == 15 for s in fronts))
        self.assertTrue(any(all(n > 0 for n in s['points']) for s in fronts))
        self.assertTrue(any(all(n > 0 for n in s['points']) for s in smooths))
        self.assertTrue(all(math.isfinite(x) for m in global_odom for x in m.pose.covariance))
        self.call('/stop')
        # The final submap must reach the backend before its map-save service runs.
        self.wait_until(lambda: any(t.header.stamp == frames[-1].odometry.header.stamp
                                    for t in map_tfs), 15)
        self.call('/backend_node/save_map')
        self.assertTrue((root / 'map/keyframes.txt').is_file())
        self.assertTrue(list((root / 'map/clouds').glob('*.pcd')))
        saved = [line.split() for line in (root / 'map/keyframes.txt').read_text().splitlines()
                 if line and not line.startswith('#')]
        last = frames[-1].odometry.header.stamp
        self.assertAlmostEqual(float(saved[-1][1]), last.sec + last.nanosec * 1e-9, delta=1e-8)


@launch_testing.post_shutdown_test()
class TestDualExit(unittest.TestCase):
    def test_clean_exit(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info)
