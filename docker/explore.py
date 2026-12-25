"""One autonomous exploration: start the simulator, press ENTER for the authors' node, measure.

The authors' dynamic_exploration_node waits for ENTER before take-off, before planning and every time
it wants a new path ("Press ENTER to Replan"). This script gives those key presses, and one more when the
drone has not moved for 4 s, as an operator would do.

Explored volume: number of voxels (0.1 m) in /dynamic_map/explored_voxel_map, counted in two ways.
"whole": the complete 3 m high map, as this topic was published in September 2023.
"clipped": only the range of the occupied voxels, as map_manager publishes it since April 2024 with
visualize_global_map: true. The walls are 2.5 m high, so this leaves out the top 0.3 m of the map.
"""
import argparse
import csv
import json
import math
import os
import pathlib
import queue
import re
import signal
import subprocess
import threading
import time

import numpy as np
import rospkg
import rospy
import yaml
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from visualization_msgs.msg import MarkerArray

import geometry

HERE = pathlib.Path(__file__).resolve().parent
TABLE_I = {"width": 848, "height": 480, "hfov_deg": 86.0, "angular_velocity": 0.8}
WALL_TOP = 2.6  # upper face of the highest voxel layer that the 2.5 m walls occupy


def merge(target, extra):
    for key, value in extra.items():
        if isinstance(value, dict):
            merge(target.setdefault(key, {}), value)
        else:
            target[key] = value


def prepare(world, settings, speed, out):
    """Write the world, robot and parameter files for this run."""
    packages = rospkg.RosPack()
    simulator = pathlib.Path(packages.get_path("uav_simulator"))
    text = (simulator / "worlds" / world["file"]).read_text()
    rate = "<real_time_update_rate>%d</real_time_update_rate>" % round(1000 * speed)
    text, count = re.subn(r"<real_time_update_rate>\d+</real_time_update_rate>", rate, text)
    if count != 1:
        raise RuntimeError("no update rate in the world file")
    (out / "run.world").write_text(text)

    urdf = (simulator / "urdf" / "quadcopter.urdf").read_text()
    overrides = {}
    merge(overrides, world.get("overrides", {}))
    if settings == "paper":
        width, height = TABLE_I["width"], TABLE_I["height"]
        hfov = math.radians(TABLE_I["hfov_deg"])
        focal = width / 2 / math.tan(hfov / 2)
        urdf = urdf.replace("<horizontal_fov>1.047198<", "<horizontal_fov>%.6f<" % hfov)
        urdf = urdf.replace("<width>640<", "<width>%d<" % width).replace("<height>480<", "<height>%d<" % height)
        intrinsics = [focal, focal, (width + 1) / 2, (height + 1) / 2]
        merge(overrides, {
            "autonomous_flight": {"desired_angular_velocity": TABLE_I["angular_velocity"]},
            "dynamic_map": {"depth_intrinsics": list(intrinsics), "image_cols": width, "image_rows": height},
            # the map also creates the onboard detector, which sizes its buffers from its own copy of these
            "onboard_detector": {"depth_intrinsics": list(intrinsics), "color_intrinsics": list(intrinsics),
                                 "image_cols": width, "image_rows": height}})
    (out / "robot.urdf").write_text(urdf)
    (out / "overrides.yaml").write_text(yaml.safe_dump(overrides or {"demo_overrides": "none"}))


class Track:
    """Ground-truth odometry of the drone."""

    def __init__(self):
        self.rows = []
        rospy.Subscriber("/CERLAB/quadcopter/odom", Odometry, self.callback, queue_size=100)

    def callback(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.rows.append((msg.header.stamp.to_sec() or rospy.get_time(), p.x, p.y, p.z, yaw))

    def still(self, seconds):
        """True when the drone has kept its place and heading for the given simulated time."""
        rows = list(self.rows[-int(40 * seconds):])
        if not rows or rows[-1][0] - rows[0][0] < seconds:
            return False
        recent = np.array([r for r in rows if r[0] >= rows[-1][0] - seconds])
        turn = np.abs(np.angle(np.exp(1j * (recent[:, 4] - recent[-1, 4]))))
        return np.ptp(recent[:, 1:4], axis=0).max() < 0.15 and turn.max() < 0.15


class People:
    """Gap between the drone's outline and the true boxes of the moving obstacles (about 20 Hz)."""

    def __init__(self, track):
        self.track, self.gap, self.contacts, self.touching = track, math.inf, 0, False
        rospy.Subscriber("/onboard_detector/GT_obstacle_bbox", MarkerArray, self.callback, queue_size=5)

    def callback(self, msg):
        if not self.track.rows:
            return
        corners = {}
        for marker in msg.markers:
            corners.setdefault(marker.ns, []).extend((p.x, p.y) for p in marker.points)
        boxes = []
        for points in corners.values():
            (x0, y0), (x1, y1) = np.min(points, axis=0), np.max(points, axis=0)
            boxes.append(np.array([[x0, y0], [x1, y0], [x1, y1], [x0, y1]]))
        row = self.track.rows[-1]
        gap = geometry.clearance([(row[1], row[2], row[4])], boxes)
        self.contacts += int(gap <= 0 and not self.touching)
        self.touching, self.gap = gap <= 0, min(gap, self.gap)


def length(rows, step=0.1):
    """Path length counting only moves of at least `step`, so hovering noise does not add up."""
    total, last = 0.0, None
    for row in rows:
        point = np.array(row[1:4])
        if last is None:
            last = point
        distance = np.linalg.norm(point - last)
        if distance >= step:
            total, last = total + distance, point
    return total


def positions(cloud):
    """Voxel centres of the explored map (n x 3)."""
    data = np.frombuffer(cloud.data, dtype=np.uint8).reshape(-1, cloud.point_step)[:, :12]
    return data.copy().view(np.float32)


def volumes(cloud, limits):
    """Explored volume of the whole map and of the range of the occupied voxels (the walls), in m3."""
    points = positions(cloud)
    low, high = limits
    inside = ((points[:, 0] > low[0]) & (points[:, 0] < high[0]) & (points[:, 1] > low[1])
              & (points[:, 1] < high[1]) & (points[:, 2] < WALL_TOP))
    return len(points) * 1e-3, int(inside.sum()) * 1e-3


class Explorer:
    """The authors' node as a child process with its key presses."""

    def __init__(self, out):
        shims = out / "shims"
        shims.mkdir()
        # run() also records a rosbag of the visualisation topics; it is not used here
        (shims / "rosbag").write_text("#!/bin/sh\nexit 0\n")
        (shims / "rosbag").chmod(0o755)
        env = dict(os.environ, PATH="%s:%s" % (shims, os.environ["PATH"]))
        node = subprocess.run(["catkin_find", "--first-only", "--libexec", "autonomous_flight",
                               "dynamic_exploration_node"], check=True, capture_output=True, text=True)
        self.process = subprocess.Popen([node.stdout.strip()], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                        stderr=subprocess.STDOUT, text=True, errors="replace", env=env)
        self.lines = queue.Queue()
        self.log = open(out / "node.log", "w")
        threading.Thread(target=self.read, daemon=True).start()

    def read(self):
        for line in self.process.stdout:
            self.log.write("%.2f %s" % (rospy.get_time(), line))
            self.log.flush()
            self.lines.put(line)

    def enter(self):
        self.process.stdin.write("\n")
        self.process.stdin.flush()

    def wait_for(self, text, wall_seconds):
        end = time.time() + wall_seconds
        while time.time() < end:
            try:
                if text in self.lines.get(timeout=1.0):
                    return
            except queue.Empty:
                if self.process.poll() is not None:
                    break
        raise RuntimeError("the node did not print: %s (exit code %s)" % (text, self.process.poll()))


def explore(world, out, max_wall):
    """Fly until the stop rule of the comparison; returns the samples and counters."""
    rospy.init_node("explore_demo", anonymous=True, disable_signals=True)
    track = Track()
    rospy.wait_for_message("/CERLAB/quadcopter/odom", Odometry, timeout=240)
    rospy.wait_for_message("/camera/depth/image_raw", rospy.AnyMsg, timeout=240)
    people = People(track) if world.get("moving") else None
    node = Explorer(out)
    node.wait_for("PRESS ENTER to continue", 120)
    node.enter()
    node.wait_for("Takeoff succeed", 240)
    node.enter()
    node.wait_for("PRESS ENTER to Start Planning", 120)
    rospy.sleep(1.0)
    node.enter()

    boxes = geometry.load_boxes(out / "run.world")
    corners = np.vstack(boxes)
    limits = (corners.min(0), corners.max(0))
    target = 0.95 * world["fig7_hire_m3"]
    start, wall_start = rospy.get_time(), time.time()
    counts = {"enter": 0, "enter_watchdog": 0, "planned": 0, "stops": 0}
    planning, samples = [], []
    last_enter, next_sample, reason, wanted = start, start, None, False
    t95 = {"clipped": None, "whole": None}
    while reason is None:
        time.sleep(0.02)
        now = rospy.get_time()
        while not node.lines.empty():
            line = node.lines.get()
            if "Press ENTER to Replan" in line or "PRESS ENTER to Replan" in line:
                wanted = True
            elif "DEP planning time" in line:
                counts["planned"] += 1
                planning.append(float(re.search(r"time: ([\d.e+-]+)s", line).group(1)))
            elif "Stop" in line:
                counts["stops"] += 1
            elif "Current score is 0" in line:
                reason = "planner reports score 0"
        answered = counts["planned"] == counts["enter"]
        stuck = track.still(4.0) and now - last_enter > 4.0
        if answered and ((wanted and now - last_enter > 0.5) or stuck):
            counts["enter_watchdog"] += int(stuck and not wanted)
            counts["enter"] += 1
            wanted, last_enter = False, now
            node.enter()
        if now >= next_sample or reason:
            cloud = rospy.wait_for_message("/dynamic_map/explored_voxel_map", PointCloud2, timeout=120)
            stamp = rospy.get_time() - start
            whole, clipped = volumes(cloud, limits)
            samples.append((round(stamp, 2), whole, clipped, round(time.time() - wall_start, 1)))
            for name, value in (("whole", whole), ("clipped", clipped)):
                if t95[name] is None and value >= target:
                    t95[name] = stamp
            if int(stamp) % 30 < 5:
                print("[demo]   t=%5.0f s  explored %6.0f m3, clipped %6.0f m3  (wall %4.0f s)"
                      % (stamp, whole, clipped, samples[-1][3]))
            next_sample = now + 5.0
        elapsed = rospy.get_time() - start
        if node.process.poll() is not None:
            reason = "node ended with code %d" % node.process.returncode
        elif t95["whole"] is not None and elapsed >= world["fig7_end_s"]:
            reason = "volume reached"
        elif elapsed >= 1.5 * world["time_s"]:
            reason = "time limit"
        elif time.time() - wall_start > max_wall:
            reason = "wall-clock limit"
    end = rospy.get_time()
    node.process.kill()
    rows = [r for r in track.rows if start <= r[0] <= end]
    with open(out / "volume.csv", "w", newline="") as stream:
        csv.writer(stream).writerows([("t_s", "whole_m3", "clipped_m3", "wall_s"), *samples])
    np.savetxt(out / "track.csv", np.array(rows), fmt="%.3f", delimiter=",", header="t,x,y,z,yaw")
    np.savez_compressed(out / "map.npz", voxel=np.floor(positions(cloud) * 10).astype(np.int16))
    table = np.array(samples)
    measures = {}
    for column, name in ((1, "whole"), (2, "clipped")):
        until = [r for r in rows if t95[name] is None or r[0] - start <= t95[name]]
        measures[name] = {"t95_s": t95[name], "length_t95_m": length(until), "volume_end_m3": float(table[-1, column]),
                          "volume_fig7_end_m3": float(np.interp(world["fig7_end_s"], table[:, 0], table[:, column]))}
    return {
        "end_reason": reason, "duration_s": end - start, **measures,
        "length_total_m": length(rows), "length_total_all_moves_m": length(rows, 0.0),
        "clearance_m": geometry.clearance([(r[1], r[2], r[4]) for r in rows], boxes),
        "people_gap_m": people.gap if people else None, "people_contacts": people.contacts if people else None,
        "height_range_m": [min(r[3] for r in rows), max(r[3] for r in rows)],
        "planning_mean_s": float(np.mean(planning)) if planning else None,
        "planning_max_s": float(np.max(planning)) if planning else None,
        "real_time_factor": float(table[-1, 0] / max(table[-1, 3], 1e-6)), "counts": counts}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--world", required=True)
    parser.add_argument("--settings", choices=("paper", "repo"), default="paper")
    parser.add_argument("--speed", type=float, default=1.0)
    parser.add_argument("--max-wall", type=float, default=5400)
    parser.add_argument("--out", type=pathlib.Path, required=True)
    args = parser.parse_args()
    world = yaml.safe_load((HERE / "worlds.yaml").read_text())[args.world]
    args.out.mkdir(parents=True)
    prepare(world, args.settings, args.speed, args.out)
    print("[demo] %s, %s settings -> %s" % (args.world, args.settings, args.out))
    with open(args.out / "launch.log", "w") as log:
        launch = subprocess.Popen(
            ["roslaunch", str(HERE / "sim.launch"), "world:=%s" % (args.out / "run.world"),
             "urdf:=%s" % (args.out / "robot.urdf"), "overrides:=%s" % (args.out / "overrides.yaml")],
            stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            for _ in range(120):
                if subprocess.run(["rosparam", "get", "/use_sim_time"], capture_output=True).returncode == 0:
                    break
                time.sleep(1)
            result = explore(world, args.out, args.max_wall)
        finally:
            os.killpg(launch.pid, signal.SIGINT)
            try:
                launch.wait(40)
            except subprocess.TimeoutExpired:
                os.killpg(launch.pid, signal.SIGKILL)
    result.update(world=args.world, settings=args.settings, speed_limit=args.speed)
    (args.out / "result.json").write_text(json.dumps(result, indent=1))
    print("[demo]   " + json.dumps(result))
    os._exit(0)  # rospy threads would wait for the ended roscore


if __name__ == "__main__":
    main()
