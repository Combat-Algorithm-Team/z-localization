"""Read captured raw odometry and dual time-tagged observations (no ground truth)."""

import json
import struct
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation, Slerp
import yaml


def transform(cfg):
    q = np.asarray(cfg["rotation_xyzw"], float)
    t = np.asarray(cfg["translation"], float)
    if (
        q.shape != (4,)
        or t.shape != (3,)
        or not np.isfinite(t).all()
        or not np.isclose(np.linalg.norm(q), 1.0, atol=1.0e-4)
    ):
        raise ValueError("invalid extrinsic translation or unit quaternion")
    out = np.eye(4)
    out[:3, :3] = Rotation.from_quat(cfg["rotation_xyzw"]).as_matrix()
    out[:3, 3] = cfg["translation"]
    return out


def points(msg, field="offset_time", scale=1e-9, absolute=False):
    if hasattr(msg, "timebase"):
        if (
            msg.point_num != len(msg.points)
            or field != "offset_time"
            or absolute
            or scale != 1.0e-9
        ):
            raise ValueError(
                "CustomMsg requires matching point count and offset_time ns"
            )
        rows = np.asarray(
            [
                (p.x, p.y, p.z, p.offset_time)
                for p in msg.points
                if (p.tag & 0x30) in (0, 0x10)
            ],
            dtype=float,
        ).reshape(-1, 4)
        ok = np.isfinite(rows).all(1) & (np.linalg.norm(rows[:, :3], axis=1) > 0.15)
        return (msg.timebase + rows[ok, 3]) * 1.0e-9, rows[ok, :3]
    fields = {f.name: f for f in msg.fields}
    names = ["x", "y", "z", field]
    types = [None, "i1", "u1", "i2", "u2", "i4", "u4", "f4", "f8"]
    dtype = np.dtype(
        dict(
            names=names,
            formats=[types[fields[k].datatype] for k in names],
            offsets=[fields[k].offset for k in names],
            itemsize=msg.point_step,
        )
    )
    raw = np.ndarray(
        (msg.height, msg.width),
        dtype.newbyteorder(">" if msg.is_bigendian else "<"),
        buffer=msg.data,
        strides=(msg.row_step, msg.point_step),
    ).reshape(-1)
    xyz = np.column_stack([raw[k] for k in names[:3]])
    stamp = msg.header.stamp.sec + 1.0e-9 * msg.header.stamp.nanosec
    t = raw[field].astype(float) * scale + (0.0 if absolute else stamp)
    valid = (
        np.isfinite(xyz).all(1) & np.isfinite(t) & (np.linalg.norm(xyz, axis=1) > 0.15)
    )
    return t[valid], xyz[valid]


def messages(path):
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import PointCloud2

    with path.open("rb") as f:
        while True:
            header = f.read(5)
            if not header:
                break
            sensor, n = struct.unpack("<BI", header)
            if sensor > 3 or n > 100_000_000:
                raise ValueError("invalid raw capture header")
            data = f.read(n)
            if len(data) != n:
                raise ValueError("truncated CDR capture")
            if sensor >= 2:
                from livox_ros_driver2.msg import CustomMsg

                yield sensor - 2, deserialize_message(data, CustomMsg)
            else:
                yield sensor, deserialize_message(data, PointCloud2)


def capture_bag(bag, destination, left, right, odometry):
    import rosbag2_py as rosbag
    from rclpy.serialization import deserialize_message
    from nav_msgs.msg import Odometry

    reader = rosbag.SequentialReader()
    reader.open(
        rosbag.StorageOptions(uri=str(bag), storage_id="sqlite3"),
        rosbag.ConverterOptions("", ""),
    )
    kind = {topic.name: topic.type for topic in reader.get_all_topics_and_types()}
    if (
        kind.get(odometry) != "nav_msgs/msg/Odometry"
        or kind.get(left) != kind.get(right)
        or kind.get(left)
        not in ("sensor_msgs/msg/PointCloud2", "livox_ros_driver2/msg/CustomMsg")
    ):
        raise ValueError("expected two same-format LiDAR topics and raw Odometry")
    base = 0 if kind[left] == "sensor_msgs/msg/PointCloud2" else 2
    topics = {left: base, right: base + 1}
    if len(topics) != 2 or odometry in topics:
        raise ValueError(
            "two distinct point clouds and a separate raw odometry topic required"
        )
    reader.set_filter(rosbag.StorageFilter(topics=[*topics, odometry]))
    with (destination / "rays.cdr").open("xb") as f, (
        destination / "events.jsonl"
    ).open("x") as out:
        while reader.has_next():
            topic, data, _ = reader.read_next()
            if topic in topics:
                f.write(struct.pack("<BI", topics[topic], len(data)))
                f.write(data)
            elif topic == odometry:
                m = deserialize_message(data, Odometry)
                t = m.header.stamp.sec + m.header.stamp.nanosec * 1.0e-9
                p, q = m.pose.pose.position, m.pose.pose.orientation
                print(
                    json.dumps(
                        [
                            "raw",
                            0,
                            0,
                            t,
                            p.x,
                            p.y,
                            p.z,
                            q.x,
                            q.y,
                            q.z,
                            q.w,
                            m.header.frame_id,
                            m.child_frame_id,
                        ]
                    ),
                    file=out,
                )


def trajectory(path):
    with path.open() as f:
        rows = [json.loads(line) for line in f if line.startswith('["raw"')]
    a = np.array([r[3:11] for r in rows], float)
    if len(a) < 2 or not np.isfinite(a).all() or (np.diff(a[:, 0]) < 0).any():
        raise ValueError(
            "missing, non-finite or reset raw trajectory: split at session boundaries"
        )
    if len({tuple(r[11:13]) for r in rows}) != 1:
        raise ValueError("odometry frame changed during capture")
    a = a[np.unique(a[:, 0], return_index=True)[1]]
    if len(a) < 2 or np.diff(a[:, 0]).max() > 0.15:
        raise ValueError("raw trajectory gap exceeds 150 ms")
    interp = Slerp(a[:, 0], Rotation.from_quat(a[:, 4:8]))

    def at(t):
        return interp(t), np.stack(
            [np.interp(t, a[:, 0], v) for v in a[:, 1:4].T], axis=-1
        )

    return at, a[0, 0], a[-1, 0], rows[0][12] if len(rows[0]) >= 13 else ""


def deskew(run, output, window=0.3, field="offset_time", scale=1.0e-9, absolute=False):
    cfg = yaml.safe_load((run / "lio.yaml").read_text())
    at, start, end, child = trajectory(run / "events.jsonl")
    # Ray origins must be expressed in the actual odometry child frame.
    if child == "base_link":
        if "base_from_primary" not in cfg:
            raise ValueError("base_link odometry requires base_from_primary")
        left = transform(cfg["base_from_primary"])
    else:
        left = transform(cfg["sensor"]["body_from_lidar"])
    poses = [left, left @ transform(cfg["duet"])]
    if (
        not cfg["duet"].get("enabled", False)
        or np.linalg.norm(poses[0][:3, 3] - poses[1][:3, 3]) < 0.001
    ):
        raise ValueError("dual sensor mode and distinct source origins required")
    # Group by acquisition time, never by interleaved callback arrival order.
    buckets = {}
    totals = np.zeros(2, dtype=int)
    last = [-np.inf] * 2
    names = [None] * 2
    for sensor, msg in messages(run / "rays.cdr"):
        if names[sensor] not in (None, msg.header.frame_id):
            raise ValueError("sensor frame changed")
        names[sensor] = msg.header.frame_id
        t, xyz = points(msg, field, scale, absolute)
        good = (t >= start) & (t <= end)
        t, xyz = t[good], xyz[good]
        if not len(t):
            continue
        if t.min() < last[sensor] - 0.001:
            raise ValueError("time reset or overlapping sensor packets")
        last[sensor] = t.max()
        totals[sensor] += len(t)
        group = np.floor((t - start) / window).astype(int)
        for k in np.unique(group):
            mask = group == k
            buckets.setdefault(k, []).append((sensor, t[mask], xyz[mask]))
    if not totals.all() or names[0] == names[1]:
        raise ValueError("missing or indistinguishable LiDAR sources")
    print("accepted returns", totals, "frames", names, flush=True)
    output.mkdir()
    for k in sorted(buckets):
        rays = []
        source = []
        times = []
        stamp = min(end, start + (k + 1) * window)
        rot, pos = at(stamp)
        pose = np.eye(4)
        pose[:3, :3] = rot.as_matrix()
        pose[:3, 3] = pos
        for sensor, t, xyz in buckets.pop(k):
            extrinsic = poses[sensor]
            r, p = at(t)
            origin = rot.inv().apply(r.apply(extrinsic[:3, 3]) + p - pos)
            hit = origin + rot.inv().apply(r.apply(xyz @ extrinsic[:3, :3].T))
            rays.append(np.column_stack([hit, origin]).astype("f4"))
            source.append(np.full(len(t), sensor, "u1"))
            times.append(t)
        t = np.concatenate(times)
        order = np.argsort(t, kind="stable")
        np.savez(
            output / f"{k:06d}.npz",
            stamp=stamp,
            pose=pose,
            t=t[order],
            sensor=np.concatenate(source)[order],
            rays=np.vstack(rays)[order],
        )
    (output / "sensors.json").write_text(
        json.dumps(
            dict(
                names=names,
                counts=totals.tolist(),
                transforms=[p.tolist() for p in poses],
                begin=start,
                end=end,
                window=window,
            ),
            indent=2,
        )
    )
