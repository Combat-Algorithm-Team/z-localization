"""Deterministic ray, alignment, exchange and full bundle tests (no network or GT)."""

import os
from pathlib import Path
import sys
import subprocess
import shutil
import numpy as np
import pytest

PACKAGE = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(PACKAGE / "offline"))
from geometry import Frame, layers, moving, visibility
from acquisition import transform
from zlio_offline import alignment, hw_import


def test_origins_buckets_and_occlusion():
    rays = []
    stamps = []
    for i in range(8):
        # Same-time observations from two scanners count only once. Rays in
        # later windows start on opposite sides and stop on the far wall.
        for j in range(2):
            o = -2.0 if j == 0 else 2.0
            x = 0.05 if i == 0 else -o
            rays.append([x, 0.05, 0.05, o, 0.05, 0.05])
            stamps.append(i + 0.1 * j)
    f = Frame(8.0, np.eye(4), np.array(rays), np.tile([0, 1], 8), np.array(stamps))
    counts = visibility([f], [f.pose], 0.1)[0]
    assert list(counts[0]) == [1, 7] and moving(counts)[0]
    assert not moving(counts)[2:].any() and counts[2, 1] == 0
    # Origin behind the candidate: a fabricated central origin would remove it.
    f.rays[2:, 0] = 4.0
    f.rays[2:, 3] = 1.0
    assert visibility([f], [f.pose], 0.1)[0][0, 1] == 0
    f.t[-1] = -1.0
    with pytest.raises(ValueError):
        visibility([f], [f.pose], 0.1)


def test_recurrent_low_edges_survive_and_calibration_is_checked(tmp_path):
    keep, weights = layers(
        np.array([[0.0, 0, 0], [0.0, 0, 0.3], [0.0, 0, 0.8]]),
        np.array([[20, 0], [9, 45], [1, 9]]),
        True,
    )
    assert keep.tolist() == [True, True, False] and np.isfinite(weights).all()
    with pytest.raises(ValueError):
        transform(dict(rotation_xyzw=[0.0, 0, 0, 0], translation=[0.0, 0, 0]))
    p = tmp_path / "landmarks.csv"
    p.write_text("0,0,0,1,1,0\n1,0,0,2,1,0\n2,0,0,3,1,0\n")
    with pytest.raises(ValueError):
        alignment(p)
    p.write_text("0,0,0,1,1,0\n1,0,0,2,1,0\n0,1,0,1,2,0\n")
    np.testing.assert_allclose(alignment(p)[:3, 3], [1, 1, 0])


def test_exchange_and_three_loadable_bundles(tmp_path):
    src = tmp_path / "frames"
    src.mkdir()
    rng = np.random.default_rng(31)
    cloud = rng.uniform(-2, 2, (900, 3))
    rays = np.column_stack([cloud, np.zeros_like(cloud)])
    for i in range(4):
        np.savez(
            src / f"{i}.npz",
            pose=np.eye(4),
            stamp=i + 1.0,
            t=np.full(len(cloud), i + 0.5),
            sensor=np.arange(len(cloud)) % 2,
            rays=rays,
        )
    frames = [Frame.read(p) for p in sorted(src.glob("*.npz"))]

    def run(stage, *args):
        subprocess.run(
            [
                sys.executable,
                str(PACKAGE / "offline/zlio_offline.py"),
                stage,
                "--input",
                str(src),
                "--out",
                str(tmp_path / stage),
                *args,
            ],
            check=True,
        )

    run("export-hw")
    hw = tmp_path / "export-hw/hw"
    shutil.copy(hw / "poses.txt", hw / "optimized_poses.txt")
    np.testing.assert_allclose(
        hw_import(hw, frames), np.stack([f.pose for f in frames])
    )
    (hw / "timestamps.csv").write_text("0,2\n")
    with pytest.raises(ValueError):
        hw_import(hw, frames)
    run(
        "build",
        "--config",
        str(PACKAGE.parents[1] / "config/backend.yaml"),
        "--tool",
        str(
            Path(os.environ["BACKEND_BINARY_DIR"]) / "rebuild_scan_context_descriptors"
        ),
    )
    for stage in "ABC":
        root = tmp_path / "build" / stage
        assert (root / "sc_descriptors.bin").stat().st_size > 0 and len(
            list((root / "clouds").glob("*.pcd"))
        ) == 4


@pytest.mark.parametrize("custom", [False, True])
@pytest.mark.parametrize("base", [False, True])
def test_bag_deskew_preserves_independent_timed_origins(tmp_path, custom, base):
    import rosbag2_py as bag
    from rclpy.serialization import serialize_message
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import PointCloud2, PointField
    from livox_ros_driver2.msg import CustomMsg, CustomPoint
    import struct
    import yaml
    from acquisition import capture_bag, deskew

    path = tmp_path / "recording"
    capture = tmp_path / "capture"
    capture.mkdir()
    writer = bag.SequentialWriter()
    writer.open(
        bag.StorageOptions(uri=str(path), storage_id="sqlite3"),
        bag.ConverterOptions("", ""),
    )
    cloud_type = (
        "livox_ros_driver2/msg/CustomMsg" if custom else "sensor_msgs/msg/PointCloud2"
    )
    for topic, kind in [
        ("/left", cloud_type),
        ("/right", cloud_type),
        ("/raw", "nav_msgs/msg/Odometry"),
    ]:
        writer.create_topic(
            bag.TopicMetadata(name=topic, type=kind, serialization_format="cdr")
        )
    for i in [0, 1]:
        msg = Odometry()
        msg.header.frame_id = "odom"
        msg.child_frame_id = "base_link" if base else "imu"
        msg.header.stamp.sec = 1
        msg.header.stamp.nanosec = i * 100000000
        msg.pose.pose.orientation.w = 1.0
        msg.pose.pose.position.x = 0.1 * i
        writer.write("/raw", serialize_message(msg), 1000000000 + 100000000 * i)
    for idx, name in enumerate(["/left", "/right"]):
        if custom:
            m = CustomMsg(
                timebase=1000000000,
                point_num=1,
                points=[CustomPoint(x=1.0, offset_time=50000000)],
            )
        else:
            m = PointCloud2(height=1, width=1, point_step=16, row_step=16)
            m.fields = [
                PointField(name=k, offset=j * 4, count=1, datatype=7 if j < 3 else 6)
                for j, k in enumerate(["x", "y", "z", "offset_time"])
            ]
            m.data = struct.pack("<fffI", 1, 0, 0, 50000000)
        m.header.stamp.sec = 1
        m.header.frame_id = name[1:]
        writer.write(name, serialize_message(m), 1100000001 + idx)
    del writer
    left = {"rotation_xyzw": [0, 0, 0, 1], "translation": [0, 0, 0]}
    cfg = {
        "sensor": {"body_from_lidar": left},
        "base_from_primary": dict(left, translation=[0.15, 0.10, 0.2]),
        "duet": dict(left, translation=[0, -0.3, 0], enabled=True),
    }
    (capture / "lio.yaml").write_text(yaml.safe_dump(cfg))
    capture_bag(path, capture, "/left", "/right", "/raw")
    deskew(capture, tmp_path / "frames")
    f = Frame.read(tmp_path / "frames/000000.npz")
    np.testing.assert_allclose(
        f.rays,
        np.array([[0.95, 0, 0, -0.05, 0, 0], [0.95, -0.3, 0, -0.05, -0.3, 0]])
        + (np.tile([0.15, 0.10, 0.2], 2) if base else 0.),
        atol=1.0e-6,
    )
    np.testing.assert_allclose(f.t, [1.05, 1.05])
    assert f.sensor.tolist() == [0, 1]
