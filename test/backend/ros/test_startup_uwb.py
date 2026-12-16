"""无先验 Adaptive 启动。独立 ROS 域、真实后端和合成的带时间戳前端输入。"""

import atexit
from contextlib import ExitStack
import math
import os
from pathlib import Path
import tempfile
import time
import unittest

from domain_coordinator import domain_id
from geometry_msgs.msg import PoseStamped
import launch
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
import launch_testing
import launch_testing.actions
import launch_testing.asserts
from zlio.msg import FrontendFrame, FrontendOdometry
from nav_msgs.msg import Odometry
import rclpy
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header, String
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage
import yaml

_resources = ExitStack()
atexit.register(_resources.close)
YAW = .4
TX, TY = 4., 5.


def generate_test_description():
    os.environ['ROS_DOMAIN_ID'] = str(_resources.enter_context(domain_id()))
    os.environ['ROS_LOCALHOST_ONLY'] = '1'
    root = Path(_resources.enter_context(tempfile.TemporaryDirectory(prefix='startup-uwb-')))
    os.environ['ROS_LOG_DIR'] = str(root / 'logs')
    config = root / 'backend.yaml'
    # 合成数据的测量点、主 IMU 和机体原点重合。禁用合成点云的回环及切换，
    # 将本项测试中的任何全局修正限定为一次性坐标对齐。
    config.write_text(yaml.safe_dump({
        'common': {'frontend': 'zlio', 'odom_frame': 'odom', 'input_cloud_in_local_frame': True,
                   'maintenance_period': .02, 'scan_context': {'exclude_recent': 10000}},
        'trajectory': {'keyframe': {'min_interval': 0., 'max_interval': .1}},
        'adaptive': {'min_frames': 1000},
        'innovation': {'conflicts_before_suspect': 7},
        'startup_uwb': {'sigma_xy': .02, 'max_e95': .20},
        'uwb': {'topic': '/uwb_pose', 'frame': 'uwb', 'use_z': False, 'time_offset_seconds': 0.},
    }), encoding='utf-8')
    entry = Path(__file__).resolve().parents[3] / 'launch/backend.launch.py'
    backend = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(entry)), launch_arguments={
            'config_file': str(config), 'dual_profile': 'adaptive',
            'use_uwb': LaunchConfiguration('enabled'),
        }.items())
    return launch.LaunchDescription([backend, launch_testing.actions.ReadyToTest()])


def local_xy(i, seconds=0.):
    # 先静止，再沿椭圆运动，不能靠固定样本数放行。
    phase = max(0, i - 27) * .22
    # 每秒路径点间沿弦线匀速运动，确保 7.5 ms 测量的解析真值严格符合线性插值。
    end = max(0, i + 1 - 27) * .22
    x = 6. * (1. - math.cos(phase) + seconds * (math.cos(phase) - math.cos(end)))
    y = 4. * (math.sin(phase) + seconds * (math.sin(end) - math.sin(phase)))
    return x, y


def field_xy(i, seconds=0.):
    x, y = local_xy(i, seconds)
    return (TX + x * math.cos(YAW) - y * math.sin(YAW),
            TY + x * math.sin(YAW) + y * math.cos(YAW))


class TestStartupUwb(unittest.TestCase):
    def setUp(self):
        rclpy.init()
        self.addCleanup(rclpy.shutdown)
        self.node = rclpy.create_node('startup_uwb_observer')
        self.addCleanup(self.node.destroy_node)
        self.frames = self.node.create_publisher(FrontendFrame, '/frontend/frame', 10)
        self.predictions = self.node.create_publisher(FrontendOdometry, '/frontend/odometry', 50)
        self.uwb = self.node.create_publisher(PoseStamped, '/uwb_pose', 10)
        self.transforms, self.poses, self.reports = [], [], []
        self.node.create_subscription(TFMessage, '/tf', self.observe_tf, 100)
        self.node.create_subscription(Odometry, '/localization/odometry', self.poses.append, 100)
        self.node.create_subscription(
            String, '/backend_node/adaptive_state', lambda m: self.reports.append(m.data), 100)

    def observe_tf(self, msg):
        self.transforms.extend(t for t in msg.transforms
                               if t.header.frame_id == 'map' and t.child_frame_id == 'odom')

    def spin(self, seconds, done=None):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            if done and done():
                return
            rclpy.spin_once(self.node, timeout_sec=.01)
        if done:
            self.assertTrue(done(), f'backend timed out, last reports: {self.reports[-2:]}')

    def send(self, i, outlier=False):
        frame = FrontendFrame(instance_id=901, epoch=0, sequence=i)
        odom = frame.odometry
        odom.header.frame_id = 'odom'
        odom.header.stamp.sec = 100 + i
        odom.child_frame_id = 'base_link'
        odom.pose.pose.orientation.w = 1.
        odom.pose.pose.position.x, odom.pose.pose.position.y = local_xy(i)
        for axis in range(6):
            odom.pose.covariance[7 * axis] = .01
        frame.begin = odom.header.stamp
        frame.cloud = point_cloud2.create_cloud_xyz32(
            Header(frame_id='base_link', stamp=odom.header.stamp),
            [(1. + .1*x, .1*y, 1.) for x in range(8) for y in range(8)])
        self.frames.publish(frame)
        # 高频数据只在每个测量时刻附近送一小段，观测落在两帧预测之间。
        for ns in (0, 5_000_000, 10_000_000):
            odom.header.stamp.nanosec = ns
            odom.pose.pose.position.x, odom.pose.pose.position.y = local_xy(i, ns * 1.e-9)
            self.predictions.publish(FrontendOdometry(instance_id=901, epoch=0, odometry=odom))
        self.spin(.02)
        fix = PoseStamped()
        fix.header.frame_id = 'uwb'
        fix.header.stamp.sec = 100 + i
        fix.header.stamp.nanosec = 7_500_000
        fix.pose.position.x, fix.pose.position.y = field_xy(i, .0075)
        fix.pose.orientation.w = 1.
        if outlier:
            fix.pose.position.x += 8.
        self.uwb.publish(fix)
        self.spin(.035)

    def realign(self, expected):
        client = self.node.create_client(Trigger, '/backend_node/realign')
        try:
            self.assertTrue(client.wait_for_service(timeout_sec=3))
            future = client.call_async(Trigger.Request())
            self.spin(3, future.done)
            self.assertEqual(future.result().success, expected)
        finally:
            self.node.destroy_client(client)

    def test_map_odom(self, test_args):
        self.assertIn(test_args['enabled'], ('true', 'false'))
        enabled = test_args['enabled'] == 'true'
        self.spin(12, lambda: self.frames.get_subscription_count() == 1
                  and self.predictions.get_subscription_count() == 1
                  and self.node.count_publishers('/tf') == 1
                  and self.node.count_publishers('/localization/odometry') == 1
                  and self.uwb.get_subscription_count() == int(enabled))
        for i in range(1, 27):
            self.send(i)
        self.spin(.15)
        self.assertTrue(self.reports, 'no evidence of local mapping during startup')
        if enabled:
            self.assertIn('alignment=WAITING', self.reports[-1])
            self.assertFalse(self.poses, 'stationary UWB cannot resolve global yaw')
            self.assertFalse(self.transforms, 'unverified origin leaked onto map -> odom')
        else:
            self.assertIn('alignment=OFF', self.reports[-1])
            self.assertTrue(self.transforms)
        for i in range(27, 67):
            self.send(i)
        self.spin(5, lambda: self.transforms and self.transforms[-1].header.stamp.sec >= 165
                  and self.poses and self.poses[-1].header.stamp.sec >= 165)
        if enabled:
            self.spin(3, lambda: 'alignment=ALIGNED' in self.reports[-1])
        self.realign(False)
        self.send(67, outlier=True)
        if enabled:
            # 确认离群点已被实际消费，避免因订阅或时序错误让测试误通过。
            self.spin(3, lambda: 'conflicts=1;' in self.reports[-1])
        self.send(68)
        self.send(69)
        self.spin(5, lambda: self.transforms[-1].header.stamp.sec == 169
                  and self.poses[-1].header.stamp.sec == 169)
        self.assertEqual(self.uwb.get_subscription_count(), int(enabled))
        if enabled:
            self.spin(3, lambda: 'conflicts=0;' in self.reports[-1])
            # 单次偏移被监测，连续七次冲突则锁定可疑状态，禁止静默重对齐。
            for i in range(70, 77):
                self.send(i, outlier=True)
                self.spin(3, lambda: f'conflicts={i - 69};' in self.reports[-1])
            self.assertIn('alignment=SUSPECT', self.reports[-1])
            self.send(77)
            self.send(78)
            self.spin(.2)
            self.assertLess(self.transforms[-1].header.stamp.sec, 177)
            self.assertLess(self.poses[-1].header.stamp.sec, 177)
            self.realign(True)
            self.spin(3, lambda: 'alignment=WAITING' in self.reports[-1])
            self.realign(False)
            for i in range(79, 89):
                self.send(i)
            self.assertIn('alignment=WAITING', self.reports[-1])
            self.assertLess(self.poses[-1].header.stamp.sec, 177)
            for i in range(89, 114):
                self.send(i)
            self.spin(5, lambda: 'alignment=ALIGNED' in self.reports[-1]
                      and self.poses[-1].header.stamp.sec >= 212)
            self.realign(False)
        for report in self.reports:
            self.assertIn('global_ready=false', report)
        for tf in self.transforms:
            p, q = tf.transform.translation, tf.transform.rotation
            actual = (p.x, p.y, p.z, q.x, q.y, q.z, q.w)
            if enabled:
                expected = (TX, TY, 0., 0., 0., math.sin(YAW / 2), math.cos(YAW / 2))
                for got, want in zip(actual, expected):
                    self.assertAlmostEqual(got, want, places=6, msg=str(tf))
            else:
                self.assertEqual(actual, (0., 0., 0., 0., 0., 0., 1.))
        for odom in self.poses:
            self.assertEqual(odom.header.frame_id, 'map')
            self.assertEqual(odom.child_frame_id, 'base_link')
            stamp = odom.header.stamp
            xy = (field_xy if enabled else local_xy)(stamp.sec - 100, stamp.nanosec * 1.e-9)
            self.assertAlmostEqual(odom.pose.pose.position.x, xy[0], places=6)
            self.assertAlmostEqual(odom.pose.pose.position.y, xy[1], places=6)


@launch_testing.post_shutdown_test()
class TestBackendExit(unittest.TestCase):
    def test_clean_exit(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info)
