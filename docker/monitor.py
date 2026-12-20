#!/usr/bin/env python3
"""Headless C2-Explorer trial monitor (ROS 1).

Waits until every exploration FSM is in WAIT_TRIGGER, sends the RViz-equivalent trigger
(/move_base_simple/goal), then records, per drone, the odometry (path length, mean speed) and the
simulated LiDAR clouds (coverage of the ground-truth map), until every drone has gone to IDLE /
FINISH (no frontier left) or the timeout. Prints one "[trial] ... PASS|FAIL" line.

Exploration time = trigger -> the last drone's final entry into IDLE (no frontier and no task),
confirmed by its IDLE -> FINISH transition 5 s later (wall-clock ROS time). IDLE alone is not the
end: idle drones are woken up by new task allocations.
Coverage = ground-truth occupied voxels (0.2 m, inside the exploration box of the map yaml) seen
by any drone's simulated LiDAR within the 10 m mapping range / all such voxels.
"""
import re
import sys
import time

import numpy as np
import rospy
import yaml
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Log
from sensor_msgs.msg import PointCloud2

VOX = 0.2
MAP_RANGE = 10.0


def load_pcd_xyz(path):
    with open(path, "rb") as f:
        header = {}
        while True:
            line = f.readline().decode("ascii", "replace").strip()
            if not line or line.startswith("#"):
                continue
            key, _, val = line.partition(" ")
            header[key] = val.split()
            if key == "DATA":
                break
        fields = header["FIELDS"]
        sizes = [int(s) for s in header["SIZE"]]
        types = header["TYPE"]
        counts = [int(c) for c in header.get("COUNT", ["1"] * len(fields))]
        npts = int(header["POINTS"][0])
        if header["DATA"][0] == "ascii":
            arr = np.loadtxt(f, dtype=np.float64, ndmin=2)
            cols = []
            k = 0
            for name, c in zip(fields, counts):
                if name in ("x", "y", "z"):
                    cols.append(k)
                k += c
            return arr[:, cols]
        if header["DATA"][0] != "binary":
            raise RuntimeError("unsupported PCD encoding %s" % header["DATA"][0])
        dt = []
        for name, s, t, c in zip(fields, sizes, types, counts):
            base = {"F": "f", "I": "i", "U": "u"}[t] + str(s)
            dt.append((name if name != "_" else "pad%d" % len(dt), base, (c,)) if c > 1 else
                      (name if name != "_" else "pad%d" % len(dt), base))
        data = np.frombuffer(f.read(), dtype=np.dtype(dt), count=npts)
        return np.stack([data["x"], data["y"], data["z"]], axis=1).astype(np.float64)


def voxel_keys(pts, lo):
    idx = np.floor((pts - lo) / VOX).astype(np.int64)
    return (idx[:, 0] << 42) | (idx[:, 1] << 21) | idx[:, 2]


def cloud_xyz(msg):
    off = {f.name: f.offset for f in msg.fields}
    n = msg.width * msg.height
    if n == 0:
        return np.zeros((0, 3))
    raw = np.frombuffer(msg.data, dtype=np.uint8).reshape(n, msg.point_step)
    out = np.empty((n, 3), dtype=np.float32)
    for j, k in enumerate("xyz"):
        out[:, j] = raw[:, off[k]:off[k] + 4].copy().view(np.float32)[:, 0]
    return out.astype(np.float64)


def main():
    rospy.init_node("c2_monitor", anonymous=True, disable_signals=True)
    label = rospy.get_param("~label", "trial")
    n = int(rospy.get_param("~drones", 4))
    timeout = float(rospy.get_param("~timeout", 300))
    pcd = rospy.get_param("~pcd")
    cfg = yaml.safe_load(open(rospy.get_param("~map_yaml")))
    max_time = float(rospy.get_param("~max_time", 1e9))
    min_cov = float(rospy.get_param("~min_coverage", 0.85))
    traj_csv = rospy.get_param("~traj_csv", "")
    settle = float(rospy.get_param("~settle", 10.0))
    launch_log = rospy.get_param("~launch_log", "")

    lo = np.array([cfg["sdf_map/box_min_%s" % a] for a in "xyz"])
    hi = np.array([cfg["sdf_map/box_max_%s" % a] for a in "xyz"])
    gt = load_pcd_xyz(pcd)
    gt = gt[np.all((gt >= lo) & (gt <= hi), axis=1)]
    gt_keys = np.unique(voxel_keys(gt, lo))

    state = {"wait": set(), "trig": set(), "done": {}, "idle": {}, "started": None}
    odom = {i: [] for i in range(1, n + 1)}
    seen = set()

    def on_log(m):
        mm = re.search(r"exploration_node_(\d+)", m.name)
        if not mm:
            return
        d = int(mm.group(1))
        if "wait for trigger" in m.msg:
            state["wait"].add(d)
        elif m.msg.startswith("Start expl pos"):
            state["trig"].add(d)
        elif state["started"] is not None:
            tr = re.search(r"Drone %d from (\w+) to (\w+)" % d, m.msg)
            if not tr:
                return
            now = rospy.Time.now().to_sec()
            if tr.group(2) == "FINISH":
                # FINISH is terminal; the drone stopped working when it entered IDLE before it
                # (IDLE -> FINISH after 5 s without new frontiers or tasks).
                state["done"][d] = state["idle"].get(d, now) if tr.group(1) == "IDLE" else now
            elif tr.group(2) == "IDLE":
                state["idle"][d] = now
            else:
                state["idle"].pop(d, None)
                state["done"].pop(d, None)

    def on_odom(d):
        def cb(m):
            p = m.pose.pose.position
            odom[d].append((m.header.stamp.to_sec(), p.x, p.y, p.z))
        return cb

    def on_cloud(d):
        def cb(m):
            if state["started"] is None or not odom[d]:
                return
            pts = cloud_xyz(m)
            if not len(pts):
                return
            c = np.array(odom[d][-1][1:])
            if not np.isfinite(c).all():
                return
            pts = pts[np.linalg.norm(pts - c, axis=1) <= MAP_RANGE]
            pts = pts[np.all((pts >= lo) & (pts <= hi), axis=1)]
            seen.update(np.unique(voxel_keys(pts, lo)).tolist())
        return cb

    rospy.Subscriber("/rosout_agg", Log, on_log, queue_size=1000)
    for d in range(1, n + 1):
        rospy.Subscriber("/lidar_slam/odom_%d" % d, Odometry, on_odom(d), queue_size=100)
        rospy.Subscriber("/quad_%d/pcl_render_node/cloud" % d, PointCloud2, on_cloud(d), queue_size=2,
                         buff_size=2 ** 24)
    goal_pub = rospy.Publisher("/move_base_simple/goal", PoseStamped, queue_size=1)

    t0 = time.time()
    while len(state["wait"]) < n:
        if time.time() - t0 > 240:
            print("[trial] %s FAIL: only drones %s reached WAIT_TRIGGER" % (label, sorted(state["wait"])))
            return 1
        time.sleep(0.5)
    t_wait = time.time()
    # Give the simulated LiDARs time to fill the first local maps, like an operator watching RViz
    # before the 2D Nav Goal (a trigger with no frontier sends the FSM straight to FINISH).
    while sum(1 for d in range(1, n + 1) if odom[d]) < n or time.time() - t_wait < settle:
        time.sleep(0.5)
    goal = PoseStamped()
    goal.header.frame_id = "world"
    goal.pose.position.z = 1.0
    goal.pose.orientation.w = 1.0
    while len(state["trig"]) < n:
        goal.header.stamp = rospy.Time.now()
        goal_pub.publish(goal)
        if state["started"] is None:
            state["started"] = rospy.Time.now().to_sec()
        time.sleep(0.5)
        if time.time() - t0 > 300:
            print("[trial] %s FAIL: trigger accepted by %s only" % (label, sorted(state["trig"])))
            return 1
    t_trig = state["started"]
    print("[demo] %s: %d drones triggered" % (label, n), flush=True)

    def died():
        try:
            with open(launch_log, errors="replace") as f:
                return sorted(set(re.findall(r"\[quad_\d+/(\w+)-\d+\] process has died", f.read())))
        except IOError:
            return []

    last = time.time()
    dead = []
    while rospy.Time.now().to_sec() - t_trig < timeout and len(state["done"]) < n:
        dead = died()
        if dead:
            print("[demo] %s: node(s) died: %s" % (label, ",".join(dead)), flush=True)
            break
        if time.time() - last > 15:
            print("[demo] %s t=%.0fs coverage=%.1f%% finished=%s" % (
                label, rospy.Time.now().to_sec() - t_trig,
                100.0 * np.isin(gt_keys, np.fromiter(seen, np.int64)).mean() if seen else 0.0,
                sorted(state["done"])), flush=True)
            last = time.time()
        time.sleep(0.2)
    finished = len(state["done"]) == n
    t_end = max(state["done"].values()) if finished else rospy.Time.now().to_sec()
    expl_time = t_end - t_trig
    time.sleep(1.0)

    lengths, speeds, rows, crashed = [], [], [], []
    for d in range(1, n + 1):
        tr = np.array([o for o in odom[d] if t_trig <= o[0] <= t_end], dtype=np.float64)
        bad = ~np.isfinite(tr).all(axis=1) | (tr[:, 3] < 0.0) if len(tr) else np.zeros(0, bool)
        if bad.any():
            crashed.append(d)
            tr = tr[:np.argmax(bad)]
        if len(tr) > 1:
            seg = np.linalg.norm(np.diff(tr[:, 1:], axis=0), axis=1)
            moving = seg / np.maximum(np.diff(tr[:, 0]), 1e-6) > 0.1
            lengths.append(float(seg.sum()))
            mt = float(np.diff(tr[:, 0])[moving].sum())
            speeds.append(float(seg[moving].sum()) / mt if mt > 0 else 0.0)
            rows += [(d,) + tuple(r) for r in tr]
        else:
            lengths.append(0.0)
            speeds.append(0.0)
    if traj_csv and rows:
        np.savetxt(traj_csv, np.array(rows), delimiter=",", header="drone,t,x,y,z", fmt="%.3f")
    cov = float(np.isin(gt_keys, np.fromiter(seen, np.int64)).mean()) if seen else 0.0
    # traj_server's own per-drone flight report: "Drone k [time, length, vel, energy]"
    ts = {}
    try:
        with open(launch_log, errors="replace") as f:
            for k, ft, ln in re.findall(r"Drone (\d+) \[([-\d.]+),([-\d.]+),[-\d.]+,[-\d.]+\]", f.read()):
                ts[int(k)] = (float(ft), float(ln))
    except IOError:
        pass
    ts_txt = "traj_server time/length per drone: " + (" ".join(
        "%d:%.1fs/%.1fm" % (k, v[0], v[1]) for k, v in sorted(ts.items())) or "-")
    if ts:
        ts_txt += " (max time %.1f s, total length %.1f m)" % (
            max(v[0] for v in ts.values()), sum(v[1] for v in ts.values()))
    ok = finished and not crashed and not dead and expl_time <= max_time and cov >= min_cov
    print("[trial] %s %s: finished=%d/%d time=%.1f s (limit %.1f) total_path=%.1f m (per drone %s) "
          "mean_flight_vel=%.2f m/s coverage=%.1f%% of %d GT voxels (min %.0f%%) drone_finish_s=%s crashed=%s died=%s; %s" % (
              label, "PASS" if ok else "FAIL", len(state["done"]), n, expl_time, max_time, sum(lengths),
              "/".join("%.1f" % v for v in lengths), float(np.mean(speeds)), 100 * cov, len(gt_keys),
              100 * min_cov,
              "/".join("%.1f" % (state["done"][d] - t_trig) if d in state["done"] else "-"
                       for d in range(1, n + 1)),
              ",".join(map(str, crashed)) or "none", ",".join(dead) or "none", ts_txt), flush=True)
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
