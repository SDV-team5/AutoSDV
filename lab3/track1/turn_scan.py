"""Independent planar wall observations for low-speed Track 1 localization."""
import math

import numpy as np
from scipy.spatial import cKDTree


def points(msg):
    """Read the existing NDT input in base_link. No new LiDAR preprocessing nodes."""
    if msg.header.frame_id != 'base_link' or not 90 <= msg.width * msg.height <= 10000:
        return None
    offsets = {f.name: f.offset for f in msg.fields if f.datatype == 7 and f.count == 1}
    if (msg.row_step < msg.width*msg.point_step or len(msg.data) != msg.row_step*msg.height
            or not all(k in offsets and 0 <= offsets[k] <= msg.point_step-4 for k in 'xyz')):
        return None
    p = np.column_stack([np.ndarray((msg.height, msg.width),
                         dtype='>f4' if msg.is_bigendian else '<f4', buffer=msg.data,
                         offset=offsets[k], strides=(msg.row_step, msg.point_step)).ravel()
                         for k in 'xyz'])
    p = p[np.isfinite(p).all(axis=1)]
    return p if len(p) >= 90 else None


def same_scene(reference, scan):
    # Check the unregistered scans both ways. Moving a stopped car invalidates a bias window.
    for a, b in ((reference, scan), (scan, reference)):
        distances = cKDTree(a).query(b)[0]
        if np.median(distances) > .055 or np.percentile(distances, 80) > .16:
            return False
    return True


class Walls:
    """Point-to-line ICP in x,y,yaw. Never return the prediction as a measurement."""

    @classmethod
    def load(cls, folder, course):
        from autosdv_lab3.pointcloud_io import read_pcd
        p = read_pcd(str(folder/'pointcloud_map.pcd')).points
        p = p[np.isfinite(p).all(axis=1)]
        nearest = cKDTree(course.points[:, :2]).query(p[:, :2])[1]
        height = p[:, 2] - course.points[nearest, 2]
        return cls(p[(height > .22) & (height < 1.65), :2])

    def __init__(self, xy):
        # One representative per cell, so floor-to-ceiling stacks do not dominate.
        cells = np.unique(np.rint(xy/.04), axis=0)*.04
        if len(cells) < 100:
            raise ValueError('Insufficient wall geometry')
        tree = cKDTree(cells)
        dist, ids = tree.query(cells, k=10)
        patch = cells[ids]
        patch -= patch.mean(axis=1, keepdims=True)
        eig, vectors = np.linalg.eigh(patch.transpose(0, 2, 1) @ patch)
        keep = (eig[:, 0] < .16*eig[:, 1]) & (dist[:, -1] < .32)
        self.tree = cKDTree(cells[keep])
        self.normals = vectors[keep, :, 0]

    def match(self, scan, seed):
        sel = (scan[:, 2] > .08) & (scan[:, 2] < 1.6)
        p = scan[sel, :2]
        p = p[np.linalg.norm(p, axis=1) < 6.]
        if len(p) < 36:
            return None
        pose = np.array(seed, dtype=float)
        for _ in range(12):
            c, s = math.cos(pose[2]), math.sin(pose[2])
            arm = p @ [[c, s], [-s, c]]
            world = arm + pose[:2]
            d, ids = self.tree.query(world)
            ok = d < .23
            if ok.sum() < max(32, len(p)*.48):
                return None
            normal = self.normals[ids[ok]]
            delta = world[ok] - self.tree.data[ids[ok]]
            residual = (normal*delta).sum(axis=1)
            rot = normal[:, 1]*arm[ok, 0] - normal[:, 0]*arm[ok, 1]
            jac = np.column_stack((normal, rot))
            weight = np.minimum(1., .05 / np.maximum(np.abs(residual), 1.e-6))
            h = (jac.T * weight) @ jac
            # Reject a single wall, parallel corridor, or an unresolved heading.
            if np.linalg.eigvalsh(h)[0] < .018*len(residual):
                return None
            step = np.linalg.solve(h, -jac.T @ (weight * residual))
            pose += step
            if np.linalg.norm(pose[:2]-seed[:2]) > .16 or abs(pose[2]-seed[2]) > math.radians(5):
                return None
            if np.linalg.norm(step) < .003:
                if np.median(np.abs(residual)) > .055 or np.mean(d < .15) < .42:
                    return None
                return tuple(map(float, pose))
        return None
