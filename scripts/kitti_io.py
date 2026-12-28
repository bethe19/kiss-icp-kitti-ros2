"""Read KITTI poses and times; ground truth is returned in the lidar frame."""
import numpy as np


def load_times(data, seq):
    return np.loadtxt(data / "sequences" / seq / "times.txt")


def load_gt_lidar(data, seq):
    """KITTI poses describe the left camera. Tr maps lidar to camera points,
    so inv(Tr) * pose * Tr is the pose of the lidar."""
    for line in (data / "sequences" / seq / "calib.txt").read_text().splitlines():
        if line.startswith("Tr"):
            Tr = np.eye(4)
            Tr[:3] = np.array(line.split()[1:], float).reshape(3, 4)
    p = np.loadtxt(data / "poses" / f"{seq}.txt").reshape(-1, 3, 4)
    P = np.tile(np.eye(4), (len(p), 1, 1))
    P[:, :3] = p
    return np.linalg.inv(Tr) @ P @ Tr


def mat_to_quat(R):
    from scipy.spatial.transform import Rotation
    # KITTI matrices are rounded; from_matrix projects them back onto SO(3)
    return Rotation.from_matrix(R).as_quat()


def load_tum(path):
    from scipy.spatial.transform import Rotation
    d = np.loadtxt(path)
    P = np.tile(np.eye(4), (len(d), 1, 1))
    P[:, :3, :3] = Rotation.from_quat(d[:, 4:]).as_matrix()
    P[:, :3, 3] = d[:, 1:4]
    return P


def write_tum(path, times, poses):
    np.savetxt(path, [[t, *T[:3, 3], *mat_to_quat(T[:3, :3])] for t, T in zip(times, poses)],
               fmt="%.9f")
