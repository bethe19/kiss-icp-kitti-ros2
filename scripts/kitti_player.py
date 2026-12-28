#!/usr/bin/env python3
"""Publish KITTI scans to KISS-ICP in lockstep and save its trajectory.

Each scan is published only after the odometry of the previous one arrived, so
no scan is dropped whatever the speed of the computer. The time from publishing
a scan to receiving its pose is saved as the time per scan. It includes the
ROS 2 transport, so it is an upper bound on the time of the algorithm.
"""
import argparse, array, sys, time
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path as PathMsg
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2, PointField

from kitti_io import load_gt_lidar, load_times, mat_to_quat

ROOT = Path(__file__).resolve().parents[1]


def correct_scan(pts, deg=0.205):
    """Vertical-angle correction of the KITTI scans (Rodrigues formula).

    Same operation as _correct_kitti_scan in the KISS-ICP Python package,
    which the ROS 2 node does not apply.
    """
    a = np.deg2rad(deg)
    axis = np.cross(pts, [0.0, 0.0, 1.0])
    axis /= np.maximum(np.linalg.norm(axis, axis=1, keepdims=True), 1e-12)
    # the axis is perpendicular to the point, so the third Rodrigues term is 0
    return pts * np.cos(a) + np.cross(axis, pts) * np.sin(a)


class Player(Node):
    def __init__(self):
        super().__init__("kitti_player")
        q = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(PointCloud2, "/velodyne_points", q)
        self.gt_pub = self.create_publisher(PathMsg, "/ground_truth", latched)
        self.est_pub = self.create_publisher(PathMsg, "/estimate", latched)
        self.create_subscription(Odometry, "/kiss/odometry", self.on_odom, 10)
        self.odom = None

    def on_odom(self, m):
        self.t_recv = time.perf_counter()
        self.odom = m

    def cloud(self, xyz, intensity, stamp):
        m = PointCloud2()
        m.header.stamp = stamp
        m.header.frame_id = "velodyne"
        data = np.column_stack([xyz, intensity]).astype(np.float32)
        m.height, m.width = 1, len(data)
        m.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                    for i, n in enumerate(("x", "y", "z", "intensity"))]
        m.point_step, m.row_step, m.is_dense = 16, 16 * len(data), True
        m.data = array.array("B", data.tobytes())
        return m

    def pose_stamped(self, p, q, stamp):
        m = PoseStamped()
        m.header.frame_id, m.header.stamp = "odom_lidar", stamp
        m.pose.position.x, m.pose.position.y, m.pose.position.z = map(float, p)
        (m.pose.orientation.x, m.pose.orientation.y,
         m.pose.orientation.z, m.pose.orientation.w) = map(float, q)
        return m


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("sequence")
    ap.add_argument("--out", type=Path, required=True, help="output prefix")
    ap.add_argument("--data", type=Path, default=ROOT / "data")
    ap.add_argument("--no-correction", action="store_true")
    ap.add_argument("--rate", type=float, help="maximum scans per second")
    ap.add_argument("--paths", action="store_true", help="publish paths for RViz")
    a = ap.parse_args()

    files = sorted((a.data / "sequences" / a.sequence / "velodyne").glob("*.bin"))
    times, gt = load_times(a.data, a.sequence), load_gt_lidar(a.data, a.sequence)
    rclpy.init()
    node = Player()
    t0 = time.time()
    while node.pub.get_subscription_count() == 0 or node.count_publishers("/kiss/odometry") == 0:
        rclpy.spin_once(node, timeout_sec=0.1)
        if time.time() - t0 > 20:
            sys.exit("KISS-ICP node not found")
    time.sleep(0.5)

    # stamps start at the current time: if they went back between two runs,
    # RViz and tf would drop the second run as old data
    base = time.time()

    def to_stamp(t):
        ns = int(round((t + base) * 1e9))
        return rclpy.time.Time(nanoseconds=ns).to_msg()

    if a.paths:
        g = PathMsg(); g.header.frame_id = "odom_lidar"
        g.poses = [node.pose_stamped(T[:3, 3], mat_to_quat(T[:3, :3]), to_stamp(t))
                   for T, t in zip(gt, times)]
        node.gt_pub.publish(g)
    est = PathMsg(); est.header.frame_id = "odom_lidar"
    rows, ms = [], []
    for k, f in enumerate(files):
        tick = time.perf_counter()
        raw = np.fromfile(f, dtype=np.float32).reshape(-1, 4)
        xyz = raw[:, :3].astype(np.float64)
        if not a.no_correction:
            xyz = correct_scan(xyz)
        msg = node.cloud(xyz, raw[:, 3], to_stamp(times[k]))
        node.odom = None
        start = time.perf_counter()
        node.pub.publish(msg)
        while node.odom is None or node.odom.header.stamp != msg.header.stamp:
            rclpy.spin_once(node, timeout_sec=0.05)
            if time.perf_counter() - start > 20:
                sys.exit(f"no odometry for scan {k}")
        ms.append(1e3 * (node.t_recv - start))
        p, q = node.odom.pose.pose.position, node.odom.pose.pose.orientation
        rows.append([times[k], p.x, p.y, p.z, q.x, q.y, q.z, q.w])
        if a.paths:
            est.poses.append(node.pose_stamped(rows[-1][1:4], rows[-1][4:], msg.header.stamp))
            node.est_pub.publish(est)
        if k % 50 == 0 or k == len(files) - 1:
            e = np.linalg.norm(np.array(rows[-1][1:4]) - gt[k][:3, 3])
            print(f"scan {k + 1:4d}/{len(files)}  x={p.x:8.2f} m  y={p.y:7.2f} m  "
                  f"{ms[-1]:5.1f} ms  error {e:.2f} m", flush=True)
        if a.rate:
            time.sleep(max(0.0, 1 / a.rate - (time.perf_counter() - tick)))
    a.out.parent.mkdir(parents=True, exist_ok=True)
    np.savetxt(f"{a.out}.tum", rows, fmt="%.9f")
    np.savetxt(f"{a.out}.ms", ms, fmt="%.3f")
    print(f"saved {a.out.name}.tum, mean {np.mean(ms):.1f} ms per scan")
    node.destroy_node(); rclpy.shutdown()


if __name__ == "__main__":
    main()
