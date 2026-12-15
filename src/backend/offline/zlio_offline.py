#!/usr/bin/env python3
"""Offline dual-MID360 mapping. All output directories must be new."""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import time
import numpy as np
from scipy.spatial.transform import Rotation
import yaml
from acquisition import capture_bag, deskew
from geometry import Frame, apply, clouds, moving, optimize, sample, visibility


def pcd(path, x):
    if not len(x) or not np.isfinite(x).all():
        raise ValueError("bad PCD geometry")
    header = (
        f"# .PCD v0.7\nVERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\n"
        f"TYPE F F F F\nCOUNT 1 1 1 1\nWIDTH {len(x)}\nHEIGHT 1\n"
        f"VIEWPOINT 0 0 0 1 0 0 0\nPOINTS {len(x)}\nDATA binary\n"
    )
    with path.open("xb") as f:
        f.write(header.encode())
        np.column_stack([x, np.zeros(len(x))]).astype("<f4").tofile(f)


def pose_line(T):
    return [*T[:3, 3], *Rotation.from_matrix(T[:3, :3]).as_quat()]


def hw_export(path, frames, P, local):
    path.mkdir()
    with (path / "poses.txt").open("x") as f, (path / "timestamps.csv").open(
        "x"
    ) as stamp:
        for i, (frame, T, (pts, _)) in enumerate(zip(frames, P, local)):
            print("se3(" + ",".join(map(str, pose_line(T))) + ")", file=f)
            print(i, frame.stamp, sep=",", file=stamp)
            pcd(path / f"frame_{i}.pcd", pts)


def hw_import(path, frames):
    rows = (path / "optimized_poses.txt").read_text().splitlines()
    stamps = np.loadtxt(path / "timestamps.csv", delimiter=",", ndmin=2)
    if (
        len(rows) != len(frames)
        or len(stamps) != len(frames)
        or not np.array_equal(stamps[:, 0], np.arange(len(frames)))
        or not np.array_equal(stamps[:, 1], [f.stamp for f in frames])
    ):
        raise ValueError("HW optimized poses have different frame identity or length")
    out = []
    for row in rows:
        if not row.startswith("se3(") or not row.endswith(")"):
            raise ValueError("bad se3 row")
        a = np.array(list(map(float, row[4:-1].split(","))))
        if (
            len(a) != 7
            or not np.isfinite(a).all()
            or not np.isclose(np.linalg.norm(a[3:]), 1.0, atol=1e-4)
        ):
            raise ValueError("nonfinite or malformed pose")
        T = np.eye(4)
        T[:3, :3] = Rotation.from_quat(a[3:]).as_matrix()
        T[:3, 3] = a[:3]
        out.append(T)
    return np.stack(out)


def alignment(path):
    if path is None:
        return np.eye(4)
    pairs = np.loadtxt(path, delimiter=",", ndmin=2)
    if pairs.shape[1] != 6 or len(pairs) < 3 or not np.isfinite(pairs).all():
        raise ValueError("need >=3 x,y,z,X,Y,Z landmarks")
    a, b = pairs[:, :3], pairs[:, 3:]
    A, B = a - a.mean(0), b - b.mean(0)
    if min(np.linalg.matrix_rank(A), np.linalg.matrix_rank(B)) < 2:
        raise ValueError("collinear landmarks")
    u, _, v = np.linalg.svd(B.T @ A)
    T = np.eye(4)
    T[:3, :3] = u @ np.diag([1, 1, np.linalg.det(u @ v)]) @ v
    T[:3, 3] = b.mean(0) - T[:3, :3] @ a.mean(0)
    if np.max(np.linalg.norm(apply(T, a) - b, axis=1)) > 0.15:
        raise ValueError("inconsistent landmarks")
    return T


def bundle(root, frames, poses, local, config, tool, remove=None):
    staging = root.with_suffix(".partial")
    staging.mkdir()
    (staging / "clouds").mkdir()
    merged = []
    with (staging / "keyframes.txt").open("x") as f:
        print("# backend_map 1\n# index timestamp tx ty tz qx qy qz qw", file=f)
        for frame, T, (xyz, _) in zip(frames, poses, local):
            world = apply(T, xyz)
            if remove is not None:
                keep = np.ones(len(world), bool)
                for box in remove:
                    keep &= ~((world >= box[:3]) & (world <= box[3:])).all(1)
                xyz, world = xyz[keep], world[keep]
            if len(xyz) < 30:
                continue
            i = len(merged)
            merged.append(world)
            print(i, frame.stamp, *pose_line(T), file=f)
            pcd(staging / "clouds" / f"{i:06d}.pcd", xyz)
    if not merged:
        raise ValueError("empty map")
    world = np.vstack(merged)
    final = world[sample(world, 0.10)]
    pcd(staging / "map.pcd", final)
    settings = yaml.safe_load(config.read_text())
    common = settings.get("/**", {}).get("ros__parameters", settings)["common"]
    if common.get("descriptor_type", "scan_context") != "scan_context":
        raise ValueError("this offline exporter requires Scan Context")
    params = common["scan_context"]
    cmd = [str(tool), "--bundle", str(staging)]
    for key, value in params.items():
        arg = "level" if key == "level_with_odom_roll_pitch" else key.replace("_", "-")
        cmd.extend(["--" + arg, str(value).lower()])
    subprocess.run(cmd, check=True)
    if not (staging / "sc_descriptors.bin").stat().st_size:
        raise RuntimeError("no descriptors")
    staging.rename(root)
    return dict(keyframes=len(merged), points=len(world), merged=len(final))


def clean_stats(scores):
    counts = np.vstack(scores)
    h, f = counts.T
    return dict(
        returns=len(h),
        dynamic=int(np.sum(moving(counts))),
        unconfirmed=int(np.sum(h < 2)),
    )


def run(args):
    t0 = time.monotonic()
    out = args.out.resolve()
    out.mkdir(parents=True, exist_ok=False)
    if args.command == "deskew":
        source = args.input
        if args.bag:
            source = out / "capture"
            source.mkdir()
            shutil.copy(args.lio, source / "lio.yaml")
            capture_bag(args.bag, source, args.left, args.right, args.odom)
        deskew(
            source, out / "frames", args.window, args.field, args.scale, args.absolute
        )
        return
    frames = [Frame.read(p) for p in sorted(args.input.glob("*.npz"))]
    if len(frames) < 3 or np.any(np.diff([f.stamp for f in frames]) <= 0):
        raise ValueError("need at least three ordered frames")
    if not np.array_equal(
        np.unique(np.concatenate([f.sensor for f in frames])), [0, 1]
    ):
        raise ValueError("need both LiDAR sources")
    if any(a.t[-1] > b.t[0] for a, b in zip(frames, frames[1:])):
        raise ValueError("overlapping acquisition windows")
    poses = np.stack([f.pose for f in frames])
    A = alignment(args.landmarks)
    remove = (
        None
        if args.exclude is None
        else np.loadtxt(args.exclude, delimiter=",", ndmin=2)
    )
    if remove is not None and (
        remove.shape[1] != 6
        or not np.isfinite(remove).all()
        or (remove[:, :3] >= remove[:, 3:]).any()
    ):
        raise ValueError("exclude boxes: xmin,ymin,zmin,xmax,ymax,zmax")
    report = {
        "source": str(args.input.resolve()),
        "alignment": A.tolist(),
        "voxel": args.voxel,
        "sources": [int(sum(np.sum(f.sensor == i) for f in frames)) for i in [0, 1]],
    }

    def export(name, P, geometry):
        report[name] = bundle(
            out / name, frames, A @ P, geometry, args.config, args.tool, remove
        )
        np.save(out / (name + "_poses.npy"), P)
        report["seconds"] = time.monotonic() - t0
        (out / "report.json").write_text(json.dumps(report, indent=2))
        print(name, report[name], report["seconds"], flush=True)

    raw = clouds(frames, poses)
    if args.command == "export-hw":
        hw_export(out / "hw", frames, poses, raw)
        return
    export("A", poses, raw)
    if args.hw:
        B = hw_import(args.hw, frames)
        report["first_graph"] = {
            "engine": "external HWSentryNav26",
            "directory": str(args.hw),
        }
    else:
        B, report["first_graph"] = optimize(raw, poses)
    export("B", B, raw)
    del raw
    first = visibility(frames, B, args.voxel)
    report["rough"] = clean_stats(first)
    clean = clouds(frames, B, first)
    del first
    C, report["second_graph"] = optimize(clean, B)
    del clean
    final = visibility(frames, C, args.voxel)
    report["final"] = clean_stats(final)
    export("C", C, clouds(frames, C, final, strict=True))
    with (out / "SHA256SUMS").open("x") as manifest:
        for p in sorted(out.rglob("*")):
            if p.is_file() and p.name != "SHA256SUMS":
                print(
                    hashlib.sha256(p.read_bytes()).hexdigest(),
                    p.relative_to(out),
                    sep="  ",
                    file=manifest,
                )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("command", choices=["deskew", "export-hw", "build"])
    parser.add_argument("--input", type=Path, help="capture dir or frames dir")
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--bag", type=Path)
    parser.add_argument("--lio", type=Path)
    parser.add_argument("--left", default="/livox/lidar")
    parser.add_argument("--right", default="/livox/lidar2")
    parser.add_argument("--odom", default="/odometry")
    parser.add_argument("--window", type=float, default=0.30)
    parser.add_argument("--field", default="offset_time")
    parser.add_argument("--scale", type=float, default=1.0e-9)
    parser.add_argument("--absolute", action="store_true")
    parser.add_argument("--hw", type=Path)
    parser.add_argument("--config", type=Path)
    parser.add_argument("--landmarks", type=Path)
    parser.add_argument("--exclude", type=Path)
    parser.add_argument("--voxel", type=float, default=0.15)
    parser.add_argument(
        "--tool",
        type=Path,
        default=Path(__file__).with_name("rebuild_scan_context_descriptors"),
    )
    args = parser.parse_args()
    if args.bag and (args.input or not args.lio or args.command != "deskew"):
        parser.error("--bag requires deskew --lio and no --input")
    if not args.bag and not args.input:
        parser.error("specify --input or --bag")
    if args.command == "build" and not args.config:
        parser.error("--config backend.yaml is required")
    if not (0.03 <= args.voxel <= 1 and 0.05 <= args.window <= 1 and args.scale > 0):
        parser.error("invalid scale, resolution or window")
    run(args)


if __name__ == "__main__":
    main()
