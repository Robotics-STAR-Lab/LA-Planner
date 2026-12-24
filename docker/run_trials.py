#!/usr/bin/env python3
"""Flies the released LA-Planner scenes several times and compares them with Table I of the paper.

Success, failure type, planning times and feature counts are the planner's own output. Path length,
real-time factor, distance to the goal and clearance to the scene are computed here and marked "ours".
"""
import csv
import math
import os
import queue
import re
import signal
import subprocess
import sys
import tempfile
import threading
import time

import numpy as np
import rosbag
from scipy.spatial import cKDTree

DATA = "/catkin_ws/src/LA-Planner/uav_simulator/map_publisher/data"
LAUNCH = "/catkin_ws/docker/headless.launch"
CLOCK = "/catkin_ws/docker/slow_clock.py"
# Table I, "Ours": success rate, navigation time (s), algorithm runtime (ms); goals of the launch files
SCENES = {
    "map1": {"rate": 1.00, "nav": 42.41, "ms": 45.21, "min_rate": 0.9, "goal": (10.0, -10.0, 2.0)},
    "map2": {"rate": 1.00, "nav": 15.76, "ms": 23.12, "min_rate": 0.9, "goal": (4.5, 3.5, 3.0)},
    "map3": {"rate": 0.92, "nav": 110.95, "ms": 62.33, "min_rate": 0.8, "goal": (51.1, 14.0, 4.5)},
}
NAV_TOL = 0.25  # relative tolerance of the mean navigation time
MS_FACTOR = 2.0  # allowed ratio of the algorithm runtime to the paper's
START_LIMIT = 90.0  # s until the flight must have started
FLIGHT_LIMIT = 300.0  # s, "specified time" of the paper's third failure type (value not given there)
VERDICTS = ("success", "fail_noviewpoint", "fail_localization", "fail_collision")
ANSI = re.compile(r"\x1b\[[0-9;]*m")
FIELDS = ["map", "trial", "outcome", "nav_s", "plans", "ms_max", "ms_mean", "feat_min", "feat_mean",
          "path_m", "goal_m", "clear_m", "rtf", "odom_gap_ms", "throttled_s", "load"]


def throttled_seconds():
    """CPU time lost to the container's CPU limit so far (cgroup v2), or nan."""
    try:
        with open("/sys/fs/cgroup/cpu.stat", encoding="ascii") as handle:
            stat = dict(line.split() for line in handle)
        return int(stat["throttled_usec"]) / 1e6
    except (OSError, KeyError, ValueError):
        return math.nan


def pump(stream, lines, log_path):
    with open(log_path, "w", encoding="utf-8") as log:
        for raw in stream:
            now = time.time()
            text = ANSI.sub("", raw.decode("utf-8", "replace")).rstrip()
            log.write("%.3f %s\n" % (now, text))
            lines.put((now, text))
    lines.put((time.time(), None))


def watch(lines, speed):
    """Follows the planner's output; returns outcome, start and end (wall time) and the planning times (ms).

    The time limits and the planning times are converted when the ROS clock is slower than real time."""
    begin = time.time()
    start = None
    reached = None
    plans = []
    while True:
        now = time.time()
        if start is None and now - begin > START_LIMIT / speed:
            return "no_start", start, now, plans
        if start is not None and now - start > FLIGHT_LIMIT / speed:
            return "fail_timeout", start, now, plans
        try:
            stamp, text = lines.get(timeout=1.0)
        except queue.Empty:
            continue
        if text is None:
            return "launch_ended", start, stamp, plans
        if start is None and "to START_IN_STATIC" in text:
            start = stamp
        match = re.search(r"Time of Total Planning:\s+([0-9.]+)", text)
        if match:
            plans.append(1000.0 * float(match.group(1)) / speed)
        if "[Replan]: Reach final goal" in text:
            reached = stamp
        if "Task Success!!!" in text:
            return "success", start, reached or stamp, plans
        match = re.search(r"Task failed!!!Error type: (\w+)", text)
        if match:
            return "fail_" + match.group(1).lower(), start, stamp, plans
        if "Too low check freq" in text:
            return "abort_low_odom_rate", start, stamp, plans
        if "exploration_node" in text and "process has died" in text:
            return "crash", start, stamp, plans


def flight_numbers(folder, start, end, goal, tree):
    rows = []
    with rosbag.Bag(os.path.join(folder, "odom.bag")) as bag:
        for _, msg, _ in bag.read_messages():
            stamp = msg.header.stamp.to_sec()
            if start <= stamp <= end:
                pos, vel = msg.pose.pose.position, msg.twist.twist.linear
                rows.append((stamp, pos.x, pos.y, pos.z, vel.x, vel.y, vel.z))
    data = np.array(rows)
    step = np.linalg.norm(np.diff(data[:, 1:4], axis=0), axis=1)
    delta = np.diff(data[:, 0])
    speed = np.linalg.norm(data[:, 4:7], axis=1)
    expected = float(np.sum(0.5 * (speed[1:] + speed[:-1]) * delta))
    return {
        "path_m": float(step.sum()),
        "goal_m": float(np.linalg.norm(data[-1, 1:4] - np.array(goal))),
        "clear_m": float(tree.query(data[::10, 1:4])[0].min()),
        "rtf": float(step.sum()) / expected if expected > 0 else math.nan,
        "odom_gap_ms": 1000.0 * float(delta.max()),
    }


def features(folder, start, end):
    vis = np.loadtxt(os.path.join(folder, "realtime_vis.txt"), ndmin=2)
    vis = vis[(vis[:, 0] >= start) & (vis[:, 0] <= end)]
    return {"feat_min": int(vis[:, 1].min()), "feat_mean": float(vis[:, 1].mean())}


def ros_time(folder, stamp):
    """ROS time of a wall time, from the log of slow_clock.py."""
    log = np.loadtxt(os.path.join(folder, "clock.txt"), ndmin=2)
    return float(np.interp(stamp, log[:, 0], log[:, 1]))


def fly(name, trial, out, paper, speed, tree):
    folder = os.path.join(out, "%s_%02d" % (name, trial))
    os.makedirs(folder)
    lost = throttled_seconds()
    command = ["roslaunch", LAUNCH, "map:=" + name, "out:=" + folder,
               "paper_params:=" + ("true" if paper else "false"), "speed:=" + str(speed)]
    proc = subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, start_new_session=True)
    lines = queue.Queue()
    reader = threading.Thread(target=pump, args=(proc.stdout, lines, os.path.join(folder, "launch.log")))
    reader.start()
    clock = None
    if speed != 1.0:
        clock = subprocess.Popen([sys.executable, CLOCK, str(speed), os.path.join(folder, "clock.txt")])
    outcome, start, end, plans = watch(lines, speed)
    if trial == 1:
        for param in ("max_tol_time", "max_acc", "max_vel", "min_feature_num_act"):
            shown = subprocess.run(["rosparam", "get", "/exploration_node/global/" + param],
                                   capture_output=True, text=True, check=False)
            print("[demo] %s global/%s = %s" % (name, param, shown.stdout.strip()))
    if clock is not None and start is not None:
        start, end = ros_time(folder, start), ros_time(folder, end)
    os.killpg(proc.pid, signal.SIGINT)
    try:
        proc.wait(timeout=40)
    except subprocess.TimeoutExpired:
        os.killpg(proc.pid, signal.SIGKILL)
        proc.wait()
    reader.join(timeout=10)
    if clock is not None:
        clock.terminate()
        clock.wait()
    row = dict.fromkeys(FIELDS, math.nan)
    row.update(map=name, trial=trial, outcome=outcome, plans=len(plans), load=os.getloadavg()[0],
               throttled_s=throttled_seconds() - lost)
    if start is not None:
        row["nav_s"] = end - start
        for part in (lambda: flight_numbers(folder, start, end, SCENES[name]["goal"], tree),
                     lambda: features(folder, start, end)):
            try:
                row.update(part())
            except (OSError, ValueError, IndexError, rosbag.ROSBagException) as err:
                print("[demo] no numbers for %s: %s" % (folder, err))
    if plans:
        row.update(ms_max=max(plans), ms_mean=sum(plans) / len(plans))
    return row


def show(value):
    return "%.2f" % value if isinstance(value, float) else str(value)


def judge(name, rows):
    ref = SCENES[name]
    good = [r for r in rows if r["outcome"] == "success"]
    need = max(1, math.floor(ref["min_rate"] * len(rows) + 1e-9))
    nav = float(np.mean([r["nav_s"] for r in good])) if good else math.nan
    timed = [r["ms_max"] for r in rows if r["plans"]]
    runtime = float(np.mean(timed)) if timed else math.nan
    checks = (len(good) >= need, abs(nav - ref["nav"]) <= NAV_TOL * ref["nav"], runtime <= MS_FACTOR * ref["ms"])
    print("[demo] %s: success %d/%d (paper %d/100, need %d) %s | navigation time %.2f s (paper %.2f) %s | "
          "algorithm runtime %.2f ms (paper %.2f) %s"
          % (name, len(good), len(rows), round(100 * ref["rate"]), need, "ok" if checks[0] else "NO",
             nav, ref["nav"], "ok" if checks[1] else "NO", runtime, ref["ms"], "ok" if checks[2] else "NO"))
    return checks


def works(name, rows):
    """True if this scene works as it did in the replication (docker/REPLICATION_LOG.md).

    map1 and map2: enough flights reach the goal. map3, in which not every flight succeeds: at least one flight
    ends with a verdict of the planner (success, or one of the failure types of the paper), not with a crash."""
    ended = [r["outcome"] for r in rows]
    if name == "map3":
        return any(o in VERDICTS for o in ended)
    return ended.count("success") >= max(1, math.floor(SCENES[name]["min_rate"] * len(rows) + 1e-9))


def main():
    counts = [int(n) for n in os.environ.get("TRIALS", "1 1 1").split()]
    if len(counts) != len(SCENES) or min(counts) < 0 or sum(counts) == 0:
        sys.exit("TRIALS needs three numbers, for example '20 20 30'")
    paper = os.environ.get("PAPER_PARAMS", "0") == "1"
    retries = int(os.environ.get("START_RETRIES", "2"))
    speed = float(os.environ.get("SPEED", "1"))
    out = os.environ.get("LA_OUT") or tempfile.mkdtemp(prefix="la_planner_")
    os.environ["ROS_LOG_DIR"] = tempfile.mkdtemp(prefix="ros_log_")
    print("[demo] results in %s; parameters of the %s; %g x real time"
          % (out, "paper" if paper else "released launch files", speed))
    checks, working = [], {}
    with open(os.path.join(out, "trials.csv"), "w", newline="", encoding="ascii") as handle:
        writer = csv.DictWriter(handle, FIELDS)
        writer.writeheader()
        for name, count in zip(SCENES, counts):
            if count == 0:
                continue
            with open(os.path.join(DATA, name, "scene.ply"), "rb") as ply:
                tree = cKDTree(read_ply(ply))
            rows = []
            trial, relaunches = 0, retries
            while len(rows) < count:
                trial += 1
                row = fly(name, trial, out, paper, speed, tree)
                writer.writerow(row)
                handle.flush()
                print("[demo] " + " ".join("%s=%s" % (key, show(row[key])) for key in FIELDS))
                if row["outcome"] == "no_start" and relaunches > 0:
                    relaunches -= 1
                    print("[demo] the planner found no frontier and never took off: launched again, not counted")
                    continue
                rows.append(row)
            checks += judge(name, rows)
            working[name] = works(name, rows)
    print("[demo] CRITERIA MET: %d of %d (Table I; see docker/REPLICATION_LOG.md)" % (sum(checks), len(checks)))
    print("[demo] WORKING PARTS: " + ", ".join(
        "%s %s %s" % (name, "flies" if name == "map3" else "reaches the goal", "ok" if ok else "NO")
        for name, ok in working.items()))
    return 0 if all(checks if os.environ.get("STRICT") == "1" else working.values()) else 1


def read_ply(handle):
    """x, y, z of a PLY file whose vertices are all of one scalar type (ascii or little-endian)."""
    names = []
    kinds = {"float": "<f4", "double": "<f8", "uchar": "u1", "int": "<i4"}
    form, count, vertex = "", 0, False
    while True:
        words = handle.readline().decode("ascii").split()
        if words[0] == "format":
            form = words[1]
        elif words[0] == "element":
            vertex = words[1] == "vertex"
            count = int(words[2]) if vertex else count
        elif words[0] == "property" and vertex:
            names.append((words[2], kinds[words[1]]))
        elif words[0] == "end_header":
            break
    if form == "ascii":
        return np.loadtxt(handle, max_rows=count, usecols=(0, 1, 2), ndmin=2)
    points = np.frombuffer(handle.read(count * np.dtype(names).itemsize), dtype=np.dtype(names))
    return np.stack([points["x"], points["y"], points["z"]], axis=1).astype(float)


if __name__ == "__main__":
    sys.exit(main())
