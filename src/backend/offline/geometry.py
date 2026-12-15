"""Dual-origin visibility and a CPU two-level voxel-GICP pose graph.

Independent implementation for Humble (no gtsam_points dependency). Twists are
[translation,rotation] in the target frame. The original HWSentryNav26 solver
can alternatively consume the numbered PCDs in an isolated process.
"""

import ctypes as ct
from dataclasses import dataclass
import os
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
from scipy.sparse import coo_matrix
from scipy.sparse.linalg import spsolve


def apply(T, x):
    return x @ T[:3, :3].T + T[:3, 3]


def delta(x):
    T = np.eye(4)
    T[:3, 3] = x[:3]
    T[:3, :3] = Rotation.from_rotvec(x[3:]).as_matrix()
    return T


def log(T):
    return np.r_[T[:3, 3], Rotation.from_matrix(T[:3, :3]).as_rotvec()]


def visibility(frames, poses, resolution):
    path = Path(
        os.getenv("ZLIO_VISIBILITY", Path(__file__).with_name("libzlio_visibility.so"))
    )
    fn = ct.CDLL(str(path.resolve())).evidence
    fn.argtypes = [ct.c_void_p, ct.c_void_p, ct.c_size_t, ct.c_double, ct.c_void_p]
    fn.restype = ct.c_int
    sizes = np.cumsum([len(f.rays) for f in frames])
    rays = np.empty((sizes[-1], 6), "f4")
    times = np.empty(sizes[-1], "i4")
    offset = 0
    for f, T, stop in zip(frames, poses, sizes):
        # Per-acquisition origins and endpoints receive the same pose correction.
        rays[offset:stop] = apply(T, f.rays.reshape(-1, 3)).reshape(-1, 6)
        times[offset:stop] = np.floor((f.t - frames[0].t[0]) / 0.5)
        offset = stop
    counts = np.empty((len(rays), 2), "i4")
    rc = fn(
        rays.ctypes.data, times.ctypes.data, len(rays), resolution, counts.ctypes.data
    )
    if rc:
        raise ValueError(f"invalid DDA observations ({rc})")
    return np.split(counts, sizes[:-1])


def moving(evidence):
    # Protect recurrent surfaces (grazing beams often traverse a floor cell).
    hits, free = evidence.T
    return (hits <= 8) & (free >= 5) & (free > 4 * hits)


def layers(x, evidence, strict=False):
    """No absolute height cutoff. Slice local ground by cell; protect repeated edges."""
    hits, free = evidence.T
    dynamic = moving(evidence)
    keep = ~dynamic
    if strict:
        keep &= hits >= 2
    xy = np.floor(x[:, :2] / 0.45).astype(np.int64)
    _, ids = np.unique(xy[:, 0] * 1000003 + xy[:, 1], return_inverse=True)
    ground = np.full(ids.max() + 1, np.inf)
    np.minimum.at(ground, ids[keep], x[keep, 2])
    h = x[:, 2] - ground[ids]
    confidence = np.clip((hits + 0.25) / (hits + free + 1.0), 0.12, 1.0)
    weight = confidence * np.where(
        h < 0.07, 0.35, np.where((h < 1.1) & (hits < 3), 0.40, 1.0)
    )
    return keep, weight


def voxel_index(x, size):
    z = np.floor(x / size).astype(np.int64)
    if np.max(np.abs(z)) >= 2**20:
        raise ValueError("coordinates exceed voxel domain")
    return (z[:, 0] << 42) + (z[:, 1] << 21) + z[:, 2]


def sample(x, size, weights=None):
    order = (
        np.arange(len(x)) if weights is None else np.argsort(-weights, kind="stable")
    )
    return order[np.unique(voxel_index(x[order], size), return_index=True)[1]]


@dataclass
class Frame:
    stamp: float
    pose: np.ndarray
    rays: np.ndarray
    sensor: np.ndarray
    t: np.ndarray

    @classmethod
    def read(cls, path):
        with np.load(path, allow_pickle=False) as f:
            a = cls(float(f["stamp"]), f["pose"], f["rays"], f["sensor"], f["t"])
        if (
            a.rays.shape != (len(a.t), 6)
            or not len(a.t)
            or a.t.ndim != 1
            or a.sensor.shape != a.t.shape
            or a.pose.shape != (4, 4)
            or not np.isfinite(a.stamp)
            or not np.allclose(a.pose[3], [0.0, 0.0, 0.0, 1.0])
            or not np.allclose(
                a.pose[:3, :3].T @ a.pose[:3, :3], np.eye(3), atol=1.0e-5
            )
            or not np.isclose(np.linalg.det(a.pose[:3, :3]), 1.0)
            or a.t[-1] > a.stamp + 1.0e-6
            or not np.isfinite(a.rays).all()
            or not np.isfinite(a.pose).all()
            or not np.isin(a.sensor, [0, 1]).all()
            or np.any(np.diff(a.t) < 0)
            or not np.isfinite(a.t).all()
        ):
            raise ValueError(f"bad ray archive {path}")
        return a


def clouds(frames, poses, scores=None, strict=False, size=0.09):
    result = []
    for i, (f, T) in enumerate(zip(frames, poses)):
        pts = f.rays[:, :3]
        if scores is not None:
            keep, w = layers(apply(T, pts), scores[i], strict)
            pts, w = pts[keep], w[keep]
        else:
            w = np.ones(len(pts))
        if len(pts) < 30:
            raise ValueError(f"not enough structure at frame {i}")
        idx = sample(pts, size, w)
        result.append((pts[idx].astype(float), w[idx]))
    return result


class Voxels:
    def __init__(self, cloud, resolution):
        x, w = cloud
        _, gid = np.unique(voxel_index(x, resolution), return_inverse=True)
        n = np.bincount(gid)
        self.x = np.column_stack([np.bincount(gid, a) / n for a in x.T])
        self.weights = np.bincount(gid, w) / n
        self.tree = cKDTree(self.x)
        # Spatial covariance estimated on neighboring voxel centroids; eigenvalue
        # regularization limits the influence of isolated or collinear returns.
        near = self.x[self.tree.query(self.x, k=min(len(n), 9))[1]]
        if len(n) < 6:
            raise ValueError("insufficient voxel support")
        near = near - near.mean(axis=1, keepdims=True)
        C = near.transpose(0, 2, 1) @ near / near.shape[1]
        eig, U = np.linalg.eigh(C)
        self.C = (U * np.clip(eig, 0.0009, 0.045)[:, None, :]) @ U.transpose(0, 2, 1)


def register(target, source, initial, loop=False):
    T = initial.copy()
    ids = np.linspace(0, len(source.x) - 1, min(700, len(source.x)), dtype=int)
    for step in range(6):
        y = apply(T, source.x[ids])
        d, match = target.tree.query(y, distance_upper_bound=0.38 if step < 2 else 0.26)
        good = np.isfinite(d)
        if good.sum() < 32 or good.mean() < (0.56 if loop else 0.22):
            return None
        a, b = ids[good], match[good]
        p = y[good]
        e = p - target.x[b]
        R = T[:3, :3]
        W = np.linalg.inv(target.C[b] + R @ source.C[a] @ R.T)
        W *= (
            np.sqrt(target.weights[b] * source.weights[a])
            / np.maximum(1.0, d[good] / 0.09)
        )[:, None, None]
        J = np.zeros((len(p), 3, 6))
        J[:, :, :3] = np.eye(3)
        J[:, 0, 4] = p[:, 2]
        J[:, 0, 5] = -p[:, 1]
        J[:, 1, 3] = -p[:, 2]
        J[:, 1, 5] = p[:, 0]
        J[:, 2, 3] = p[:, 1]
        J[:, 2, 4] = -p[:, 0]
        JW = J.transpose(0, 2, 1) @ W
        H = (JW @ J).sum(0)
        if np.linalg.cond(H) > 1.0e7:
            return None
        update = np.linalg.solve(
            H + 1.0e-6 * np.eye(6), -(JW @ e[:, :, None]).sum(0)[:, 0]
        )
        T = delta(update) @ T
        if np.linalg.norm(update) < 1.0e-4:
            break
    correction = log(T @ np.linalg.inv(initial))
    if (
        np.linalg.norm(correction[:3]) > (0.30 if loop else 0.20)
        or np.linalg.norm(correction[3:]) > 0.10
    ):
        return None
    if np.median(d[good]) > 0.15:
        return None
    return T, float(good.mean())


def solve_graph(initial, edges):
    """Sparse robust SE(3) graph. First node fixed exactly, never GT aligned."""
    P = np.array(initial, copy=True)
    if len(P) < 2:
        return P
    if not edges:
        raise ValueError("empty graph")
    i, j, z, w = zip(*edges)
    i = np.array(i)
    j = np.array(j)
    inv = np.linalg.inv(z)

    def residual(A, B):
        D = inv @ np.linalg.inv(A) @ B
        return np.column_stack(
            (D[:, :3, 3], Rotation.from_matrix(D[:, :3, :3]).as_rotvec())
        )

    for _ in range(6):
        A, B = P[i], P[j]
        e = residual(A, B)
        scale = np.asarray(w)[:, None] * np.array([1, 1, 1, 3, 3, 3])
        scale /= np.sqrt(np.maximum(1.0, np.linalg.norm(e * scale, axis=1) / 0.1))[
            :, None
        ]
        rows = []
        cols = []
        data = []
        for side, index in enumerate([i, j]):
            jac = []
            for axis in np.eye(6):
                d = delta(axis * 1.0e-6)
                jac.append(
                    ((residual(A, B @ d) if side else residual(A @ d, B)) - e) * 1.0e6
                )
            v = np.stack(jac, axis=2) * scale[:, :, None]
            rows.append(np.repeat(np.arange(e.size), 6))
            cols.append(
                np.broadcast_to(
                    index[:, None, None] * 6 + np.arange(6), v.shape
                ).ravel()
            )
            data.append(v.ravel())
        J = coo_matrix(
            (np.concatenate(data), (np.concatenate(rows), np.concatenate(cols))),
            shape=(e.size, len(P) * 6),
        ).tocsr()[:, 6:]
        from scipy.sparse import eye

        step = spsolve(
            J.T @ J + eye(J.shape[1]) * 1.0e-7, -J.T @ (e * scale).ravel()
        ).reshape(-1, 6)
        if not np.isfinite(step).all():
            raise ValueError("graph diverged")
        P[1:] = P[1:] @ np.stack([delta(x) for x in step])
        if np.linalg.norm(step) < 1.0e-5:
            break
    return P


def optimize(clouds, poses, span=12):
    stats = dict(local_edges=0, adjacent_edges=0, loops=0, candidates=0)

    def graph(items, P, global_stage):
        vox = [Voxels(x, 0.22 if global_stage else 0.16) for x in items]
        edges = []
        for j in range(1, len(P)):
            edges.append(
                (
                    j - 1,
                    j,
                    np.linalg.inv(P[j - 1]) @ P[j],
                    0.70 if global_stage else 1.0,
                )
            )
            candidates = [j - 1]
            if global_stage:
                dist = np.linalg.norm(P[: j - 1, :3, 3] - P[j, :3, 3], axis=1)
                candidates.extend(int(i) for i in np.argsort(dist)[:5] if dist[i] < 6.0)
            elif j >= 2:
                candidates.append(j - 2)
            for i in candidates:
                loop = global_stage and j - i > 1
                initial = np.linalg.inv(P[i]) @ P[j]
                stats["candidates"] += 1
                obs = register(vox[i], vox[j], initial, loop)
                if obs is None:
                    continue
                measurement, overlap = obs
                if loop:
                    # A loop must pass reverse alignment and cycle consistency.
                    reverse = register(vox[j], vox[i], np.linalg.inv(initial), True)
                    if reverse is None:
                        continue
                    cycle = log(measurement @ reverse[0])
                    if (
                        np.linalg.norm(cycle[:3]) > 0.10
                        or np.linalg.norm(cycle[3:]) > 0.035
                    ):
                        continue
                edges.append((i, j, measurement, 1.6 * overlap))
                stats[
                    (
                        "loops"
                        if loop
                        else "adjacent_edges" if global_stage else "local_edges"
                    )
                ] += 1
        return solve_graph(P, edges)

    local = []
    groups = []
    roots = []
    for start in range(0, len(poses), span):
        chunk = clouds[start : start + span]
        P = graph(chunk, poses[start : start + span], False)
        roots.append(P[0])
        rel = np.linalg.inv(P[0]) @ P
        local.append(rel)
        xyz = np.vstack([apply(T, x) for T, (x, _) in zip(rel, chunk)])
        w = np.concatenate([w for _, w in chunk])
        idx = sample(xyz, 0.12, w)
        groups.append((xyz[idx], w[idx]))
    G = graph(groups, np.array(roots), True)
    if not stats["local_edges"] or (len(G) > 1 and not stats["adjacent_edges"]):
        raise ValueError(f"no usable registration factors: {stats}")
    return np.vstack([g @ p for g, p in zip(G, local)]), stats
