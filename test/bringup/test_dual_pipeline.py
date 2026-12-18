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
from zlio.msg import FrontendFrame
from geometry_msgs.msg import AccelStamped
from nav_msgs.msg import Odometry
import rclpy
from sensor_msgs.msg import Imu, PointCloud2, PointField
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage
import yaml

USE_CUSTOM = os.getenv('ZLIO_TEST_CUSTOM') == '1'
ADAPTIVE = os.getenv('ZLIO_TEST_ADAPTIVE') == '1'
NAVIGATION = os.getenv('ZLIO_TEST_NAVIGATION') == '1'
if USE_CUSTOM:
    from livox_ros_driver2.msg import CustomMsg, CustomPoint

_resources = ExitStack()
atexit.register(_resources.close)


def generate_test_description():
    os.environ['ROS_DOMAIN_ID'] = str(_resources.enter_context(domain_id()))
    os.environ['ROS_LOCALHOST_ONLY'] = '1'
    root = Path(_resources.enter_context(tempfile.TemporaryDirectory(prefix='zlio-dual-')))
    os.environ['ROS_LOG_DIR'] = str(root / 'logs')
    backend = root / 'backend.yaml'
    backend.write_text(yaml.safe_dump({
        'common': {'frontend': 'zlio', 'odom_frame': 'odom', 'input_cloud_in_local_frame': True},
        'uwb': {'enabled': False}, 'loop': {'enabled': False},
        'trajectory': {
            'save_directory': str(root / 'map'), 'save_on_shutdown': False,
            # Retain every submap, including the fractional tail.
            'keyframe': {'min_interval': 0.0, 'max_interval': .001},
        },
        'graph': {'fixed_lag_seconds': 0.0},
        'visualization': {'enabled': False},
    }))
    repo = Path(__file__).resolve().parents[2]
    system = IncludeLaunchDescription(PythonLaunchDescriptionSource(
        str(repo / 'launch/bringup.launch.py')), launch_arguments={
            'input_type': 'livox' if USE_CUSTOM else 'pointcloud2',
            **({} if NAVIGATION else {'output_profile': 'calibration' if USE_CUSTOM else 'debug'}),
            **({'dual_profile': 'adaptive', 'use_uwb': 'false'} if ADAPTIVE else {'dual_profile': 'legacy'}),
            'frontend_config': str(repo / 'test/bringup/lio-dual.yaml'),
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
    if ADAPTIVE:
        # Synthetic T_base_primary translates by (.15, .10, .20). These high/low
        # returns lie on the pivot and must not reach either cloud or the map.
        points.extend([(-.15, -.1, 8.), (-.15, -.1, -8.)])
    if USE_CUSTOM:
        raw = [CustomPoint(x=x, y=y, z=z, offset_time=(i+1)*100_000_000//len(points))
               for i, (x, y, z) in enumerate(points)]
        return CustomMsg(point_num=len(raw), points=raw)
    cloud = PointCloud2(height=1, width=len(points), point_step=16,
                        row_step=16 * len(points), is_dense=True)
    cloud.fields = [PointField(name=name, offset=4 * i, count=1,
                              datatype=PointField.FLOAT32 if i < 3 else PointField.UINT32)
                    for i, name in enumerate(('x', 'y', 'z', 'offset_time'))]
    cloud.data = b''.join(struct.pack('<fffI', *point, (i + 1) * 100_000_000 // len(points))
                          for i, point in enumerate(points))
    return cloud


def stamp_ns(message):
    stamp = message.header.stamp
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def receive_into(target):
    def receive(msg):
        target[stamp_ns(msg)] = msg
    return receive


def xyz(cloud, i):
    return struct.unpack_from('<fff', cloud.data, i * cloud.point_step)


def transform_point(pose, point):
    # Rotate the local point by the odometry quaternion, then translate.
    q = pose.orientation
    x, y, z = point
    a, b, c = 2*(q.y*z-q.z*y), 2*(q.z*x-q.x*z), 2*(q.x*y-q.y*x)
    t = pose.position
    return (t.x+x+q.w*a+q.y*c-q.z*b, t.y+y+q.w*b+q.z*a-q.x*c, t.z+z+q.w*c+q.x*b-q.y*a)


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

    def check_base_output(self, frames, global_odom, map_tfs):
        self.wait_until(lambda: self.odom_clouds and self.base_tfs and self.raw_odom, 10)
        if NAVIGATION:
            self.assertFalse(self.body_clouds or self.posterior)
            for topic in ('/frontend/cloud_body', '/localization/lio_world_cloud', '/lidar_odometry', '/backend_node/runtime_map',
                          '/backend_node/odom_path', '/backend_node/optimized_path',
                          '/backend_node/graph_pose', '/backend_node/causal_pose'):
                self.assertEqual(self.node.count_publishers(topic), 0, topic)
        else:
            self.assertTrue(self.matched_clouds())
        # Both decoders must retain original sampling instants, including
        # nonuniform integer rounding. Two masked returns are never exported.
        offsets = {(j+1)*100_000_000//(41*41*3+2) for j in range(41*41*3)}
        for stamp in sorted(self.odom_clouds)[::10]:
            cloud = self.odom_clouds[stamp]
            self.assertEqual(cloud.header.frame_id, 'odom')
            self.assertEqual(cloud.point_step, 28)
            self.assertEqual([f.name for f in cloud.fields], [
                'x','y','z','origin_x','origin_y','origin_z','time_offset_ns'])
            for i in range(0, cloud.width, max(1, cloud.width // 20)):
                x,y,z,dt = struct.unpack_from('<fffi', cloud.data, i*cloud.point_step+12)
                self.assertLess(math.dist([x,y,z], [.15,.10,.20]), .01)
                self.assertLessEqual(dt, 0)
                self.assertIn((stamp+dt)%100_000_000, offsets)
        for m in self.raw_odom + list(self.posterior.values()) + [f.odometry for f in frames]:
            self.assertEqual((m.header.frame_id, m.child_frame_id), ('odom', 'base_link'))
        for m in global_odom:
            self.assertEqual((m.header.frame_id, m.child_frame_id), ('map', 'base_link'))
        for frame in frames:
            self.assertEqual(frame.cloud.header.frame_id, 'base_link')
            self.assertEqual(frame.cloud.header.stamp, frame.odometry.header.stamp)
            self.check_room(frame.cloud)
        self.assertEqual({t.header.frame_id for t in self.base_tfs}, {'odom'})
        raw = {stamp_ns(m): m.pose.pose for m in self.raw_odom}
        self.assertGreater(len(self.accel), 100)
        self.assertTrue(self.accel.keys() <= raw.keys())
        for msg in self.accel.values():
            self.assertEqual(msg.header.frame_id, 'base_link')
            for v in (msg.accel.linear, msg.accel.angular):
                self.assertLess(math.hypot(v.x, v.y, v.z), 1.e-3)
        tf = {stamp_ns(t): t.transform for t in self.base_tfs}
        shared = raw.keys() & tf.keys() & {stamp_ns(m) for m in global_odom}
        self.assertTrue(shared)
        for m in global_odom:
            stamp = stamp_ns(m)
            if stamp in shared:
                self.assertEqual(tf[stamp].rotation, raw[stamp].orientation)
                a, b = m.pose.pose.orientation, raw[stamp].orientation
                dot = a.x*b.x + a.y*b.y + a.z*b.z + a.w*b.w
                self.assertAlmostEqual(abs(dot), 1., places=10)
                for axis in 'xyz':
                    self.assertAlmostEqual(getattr(m.pose.pose.position, axis),
                                           getattr(raw[stamp].position, axis), places=10)
                    self.assertEqual(getattr(tf[stamp].translation, axis),
                                     getattr(raw[stamp].position, axis))
        self.assertTrue(map_tfs)
        for t in map_tfs:
            p, q = t.transform.translation, t.transform.rotation
            self.assertEqual((p.x, p.y, p.z, q.x, q.y, q.z, q.w), (0., 0., 0., 0., 0., 0., 1.))
        # The synthetic walls and floor also catch a mere frame_id rename. Check
        # their independent coordinates in base_link before applying T_odom_base.
        for stamp in sorted(self.matched_clouds())[::10]:
            body, world = self.body_clouds[stamp], self.odom_clouds[stamp]
            self.assertEqual((body.header.frame_id, world.header.frame_id), ('base_link', 'odom'))
            self.assertEqual(body.width, world.width)
            self.check_room(body)
            pose = self.posterior[stamp].pose.pose
            for i in range(0, body.width, max(1, body.width // 20)):
                point = xyz(body, i)
                self.assertLess(math.dist(xyz(world, i), transform_point(pose, point)), 2.e-5)

    def check_room(self, cloud):
        self.assertGreater(cloud.width, 0)
        # Static room: neither the floor below the pivot nor the injected
        # vertical returns can survive. Allow small deskew/voxel errors.
        for i in range(cloud.width):
            x, y, z = xyz(cloud, i)
            self.assertLess(abs(z), 3.)
            self.assertGreater(math.hypot(x, y), .28)
        for i in range(0, cloud.width, max(1, cloud.width // 20)):
            x, y, z = xyz(cloud, i)
            self.assertLess(min(abs(x - 4.15), abs(y - 4.10), abs(z + 1.80)), .03)

    def matched_clouds(self):
        return self.body_clouds.keys() & self.odom_clouds.keys() & self.posterior.keys()

    def test_both_lidars_reach_global_mapping_and_tail_save(self, root):
        rclpy.init()
        self.addCleanup(rclpy.shutdown)
        self.node = rclpy.create_node('dual_pipeline_observer')
        self.addCleanup(self.node.destroy_node)
        imus = self.node.create_publisher(Imu, '/test/imu', 100)
        message_type = CustomMsg if USE_CUSTOM else PointCloud2
        primary = self.node.create_publisher(message_type, '/test/primary', 100)
        secondary = self.node.create_publisher(message_type, '/test/secondary', 100)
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
        if ADAPTIVE:
            frame_stamps = set()
            self.node.create_subscription(String, '/backend_node/localization_state',
                lambda m: frame_stamps.add(int(dict(pair.split('=', 1) for pair in
                    m.data.split(';'))['stamp_ns'])), 100)
            self.raw_odom, self.base_tfs = [], []
            self.accel = {}
            self.node.create_subscription(AccelStamped, '/zlio/base_accel', receive_into(self.accel), 100)
            self.body_clouds, self.odom_clouds, self.posterior = {}, {}, {}
            self.node.create_subscription(Odometry, '/odometry', self.raw_odom.append, 100)
            self.node.create_subscription(TFMessage, '/tf', lambda m: self.base_tfs.extend(
                t for t in m.transforms if t.child_frame_id == 'base_link'), 100)
            for topic, kind, store in (
                ('/lidar_odometry', Odometry, self.posterior),
                ('/frontend/cloud_body', PointCloud2, self.body_clouds),
                ('/frontend/cloud_odom', PointCloud2, self.odom_clouds),
            ):
                self.node.create_subscription(kind, topic, receive_into(store), 20)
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
                if USE_CUSTOM:
                    cloud.timebase = timestamp - 100_000_000
                primary.publish(cloud)
                if not ADAPTIVE or not 440 <= step < 520:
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
        if ADAPTIVE:
            self.wait_until(lambda: stamp_ns(frames[-1].odometry) in frame_stamps, 15)
            modes = [s['secondary_mode'] for s in fronts]
            self.assertIn('primary_only', modes)
            recovered = modes.index('primary_only') + 1
            self.assertTrue(any(s['secondary_mode'] == 'dual' and s['points'][1] > 0
                                for s in fronts[recovered:]), modes[-10:])
            stamps = [stamp_ns(t) for t in map_tfs]
            self.assertEqual(stamps, sorted(set(stamps)))
            self.assertGreater(len(set(stamps) & {stamp_ns(m) for m in global_odom}),
                               len(global_odom) // 2)
            self.check_base_output(frames, global_odom, map_tfs)
        else:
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
