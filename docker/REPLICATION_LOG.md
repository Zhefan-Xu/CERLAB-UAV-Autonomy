---
venue: ICRA
year: 2024
repo: Zhefan-Xu__CERLAB-UAV-Autonomy
url: https://github.com/Zhefan-Xu/CERLAB-UAV-Autonomy
commit: e045ce5
paper: "Heuristic-based Incremental Probabilistic Roadmap for Efficient UAV Exploration in Dynamic Environments"
languages: C++ (ROS 1 catkin, Eigen, OpenCV, PCL), Python
ros: ROS 1 Noetic
upstream_docker: none
replication_files: Dockerfile, docker/modules.txt, docker/fetch_modules.sh, docker/patches/tracking_controller.patch, docker/patches/autonomous_flight.patch, docker/sim.launch, docker/worlds.yaml, docker/run_demo.sh, docker/explore.py, docker/geometry.py, docker/summarise.py
base_image: osrf/ros:noetic-desktop-full
gpu_required: "no"
data: bundled (Gazebo worlds in the uav_simulator module)
demo: headless Gazebo exploration of the paper's Office world (Corridor and Maze by option) with the authors' HIRE planner, trajectory and controller nodes; explored volume, time, trajectory length and contacts compared with Table II and Fig. 7
run_command: docker build -t cerlab:demo . && docker run --rm --cpus=3 cerlab:demo
result: partial
result_detail: "criterion fixed before the first run not met, 3 runs per world: the current map_manager omits the 0.3 m above the 2.5 m walls from the explored-volume topic, so 95 % of the paper's volume is out of reach (at the end of the Fig. 7 axis Corridor 516, Office 1067, Maze 2037 m3; paper 612, 1203, 2349); counting the whole map (added after the first runs, secondary) gives 580, 1191, 2274 m3, and Office and Maze meet all thresholds (95 % of the paper's volume after 230 s and 642 s), but the Corridor still fails: one run of three stalled 3 m3 short and one touched the wall behind the start; trajectories 33 to 67 % shorter than in Table II, not explained; baselines not in the repository, not run"
fixes: "new Noetic Dockerfile that fetches the 8 needed submodules at fixed commits (autonomous_flight on its simulation branch); guard against division by a zero time step in tracking_controller, which gave NaN commands and destroyed the simulated drone's state; same guard in flightBase (precaution); headless launch without RViz; script that presses ENTER for every replan; Table I camera and yaw rate; map and region sized for the 41 m corridor; whole-map volume count beside the clipped topic"
image_size: 4.94 GB
build_minutes: 4
work_minutes: 185
date: "2026-12-24"
---

## Summary

The authors' exploration planner (HIRE, class `DEP` in the code) runs headless in their Gazebo worlds, on CPU. It
explored Office and Maze almost completely in every run. The pre-set criterion still **fails**, so the result is
`partial`:

- **The volume topic of the current code cannot reach the target.** Since April 2024, `map_manager` publishes explored voxels only
  over the height range of the occupied ones. The walls are 2.5 m high and the map 3 m, so the top 0.3 m is missing.
  95 % of the paper's volume is then out of reach in all three worlds.
- **The Corridor also fails without that effect.** Counting the whole map, as the topic did in
  September 2023, Office and Maze meet all the same thresholds. In the Corridor one of three runs stopped 3 m3 short, and in
  another the drone pressed against the wall behind its start. An earlier batch had a further long stall.

The whole-map count was added after two corridor runs had been seen, so it is secondary and does not decide the result.
The trajectories flown are on average 33 % (Maze) to 67 % (Corridor) shorter than in Table II (see Result); we have
no explanation for that.
The baselines GBP2 and TARE are not in the repository and were not run.

## Repository

- The main repository holds a README and nine submodules, empty in a plain clone. Commits used (`docker/modules.txt`):
  autonomous_flight e18ca9d (head of branch `simulation`, which the README asks for; the submodule points to 8216829
  on `px4`), global_planner 2afc6e3, map_manager d8112b8, onboard_detector 4b4be99, time_optimizer 0854be3,
  tracking_controller 7f8f5d7, trajectory_planner a84b491, uav_simulator 80d7a4a. `remote_control` (RViz panels only)
  is not used.
- `global_planner/include/global_planner/dep.cpp`: the paper's planner (frontier regions by blob detection, frontier,
  local and global sampling, pruning, information gain).
- `autonomous_flight/.../simulation/dynamicExploration.cpp`: the demo node. It waits for ENTER before take-off, before
  planning and for every new path.
- The three paper worlds are bundled. Matched by layout with Fig. 6: Corridor `corridor_static`, Office
  `floorplan2_static`, Maze `floorplan1_static`.
- The paper link in the README and in `global_planner` goes to arXiv 2303.00132, the authors' detection paper. The
  planner paper is arXiv 2309.09121.

## Steps

1. **Paper and criterion.** Table I, Table II and Fig. 7 were read (Fig. 7 digitised from the image). This criterion was
   written before the image was built, and not changed:
   - Volume: number of points in `/dynamic_map/explored_voxel_map` x 0.001 m3 (what the authors' own counter script uses).
     t95: first time it reaches 95 % of the final HIRE volume in Fig. 7 (612 / 1203 / 2349 m3).
   - Per world, mean of 3 runs (paper: 10). C1: t95 reached in every run, mean at most 1.25 x the Table II time.
     C2: length until t95 at most 1.25 x Table II. C3: volume at the end of the Fig. 7 axis (184 / 305 / 697 s) at least
     85 % of HIRE and above TARE. C4: no contact of the drone's outline with walls or boxes.
   - PASS needs all three worlds.
2. **Build.** `snapshots.ros.org` was replaced by `packages.ros.org`. The build then worked (`make -j3`, about 4 min).
3. **NaN in the simulated drone.** The first Office run stopped at 38 m3 with NaN odometry. A recorder showed the first
   non-finite `cmd_acc` at stamp 6.4050, with the previous one also at 6.4050. `trackingController.cpp:452-453` divides by
   `deltaTime_`, which is 0 when two timer events share a simulated time stamp; NaN times a zero gain is still NaN.
   Patched with `else if (this->deltaTime_ > 0.0)`. This can only happen with a simulated clock (see "Check of the NaN"). The same guard went into `flightBase.cpp`, as a precaution only.
4. **Crash in the detector, our own mistake.** The Table I camera was set for `/dynamic_map` but not for `/onboard_detector`,
   whose buffers stayed 640x480 (segmentation fault in `projectDepthImage`). Both are now set. That batch was
   discarded; it had one unfinished Office run (346 m3 at about 60 s).
5. **Corridor stuck at the start.** The corridor is 41 m long, the default map 40 m wide and centred on the start, so map
   and region had to be enlarged. With our first, too wide region the drone stayed at 49 m3: 64 % of the unknown space
   counted at its goal lay outside the corridor, behind the wall at its back. The region is now the inside of the walls.
   This was changed after seeing that run; the batch was discarded.
6. **First final batch: three Corridor runs**, then stopped to add the second count (next step).
7. **Missing top layer.** The maps had 95 % of every layer up to 2.6 m and exactly 0 % above. Since commits 4ece4a9 and
   ea64209 (2024-04-10) `publishMap()` limits the topic to `currMapRangeMin_/Max_`, and `raycastUpdate` extends that range
   only for voxels that have been occupied. In September 2023 it used the whole map (0b50976). The script now sets
   `visualize_global_map: false` with a large `local_map_size`, which publishes everything, and counts both ways:
   "clipped" (below 2.6 m and inside the walls, equal to the default topic up to about 10 m3) and "whole".
   Runs now stop on the whole count. This cannot change the verdict, because the clipped one cannot reach 95 %.
8. **Second final batch: nine runs**, then the documented default command as uid 1000, one run with walking people and
   one with the repository's own settings.

All runs used `--cpus=2` on a shared machine, software rendering, and about 0.8 x real time.

## Result

Nine-run batch, `SETTINGS=paper`. Times in simulated seconds from the start of planning.

| World, run | End | Clipped volume, end | Whole volume, end | t95 (whole) | Length until t95 | Smallest gap |
|---|---|---|---|---|---|---|
| Corridor 1 | 184 s | 521 m3 | 586 m3 | 181 s | 62 m | 0.08 m |
| Corridor 2 | 367 s, time limit | 514 m3 | 578 m3 | not reached (581 needed) | - | 0.03 m |
| Corridor 3 | 192 s | 521 m3 | 587 m3 | 192 s | 75 m | **-0.04 m, contact** |
| Office 1 | 305 s | 1068 m3 | 1194 m3 | 237 s | 95 m | 0.15 m |
| Office 2 | 289 s, planner finished | 1064 m3 | 1183 m3 | 237 s | 92 m | 0.18 m |
| Office 3 | 305 s | 1069 m3 | 1195 m3 | 217 s | 80 m | 0.19 m |
| Maze 1 | 697 s | 2062 m3 | 2299 m3 | 575 s | 230 m | 0.19 m |
| Maze 2 | 697 s | 2009 m3 | 2246 m3 | 696 s | 301 m | 0.07 m |
| Maze 3 | 697 s | 2040 m3 | 2275 m3 | 655 s | 263 m | 0.10 m |

| Mean of 3 runs | Corridor, paper | ours | Office, paper | ours | Maze, paper | ours |
|---|---|---|---|---|---|---|
| Volume at the end of the Fig. 7 axis, clipped (criterion) | 612 m3 | 516 | 1203 m3 | 1067 | 2349 m3 | 2037 |
| The same, whole map | 612 m3 | 580 | 1203 m3 | 1191 | 2349 m3 | 2274 |
| Time to 95 % of the paper's volume, whole map (paper: Fig. 7) | 157 s | 2 of 3 runs, 187 s | 246 s | 230 s | 611 s | 642 s |
| Length until then, whole map (paper: Table II, full exploration) | 192.8 m | 2 of 3 runs, 69 m | 231.9 m | 89 m | 427.4 m | 265 m |
| Criterion, clipped | | C1 C2 C3 C4 fail | | C1 C2 fail | | C1 C2 fail |
| Same thresholds, whole map | | C1 C2 C4 fail | | all met | | all met |

Paper lengths and times in Table II are for the full exploration; ours stop at 95 % of the volume. The total lengths flown
are the fairer comparison: 53 to 75 m, 117 to 123 m and 267 to 303 m, still far below the paper's 192.8, 231.9 and 427.4 m.
Does the paper count the length differently, or did its version of the planner fly more?

First batch, Corridor only (default clipped topic, no whole count):

| Run | End | Volume at 184 s | Volume at the end | Length | Gap |
|---|---|---|---|---|---|
| 1 | 256 s, planner finished (paper: 244.8 s) | 518 m3 | 539 m3 | 89 m | 0.08 m |
| 2 | 367 s, time limit | 273 m3 | 392 m3 | 57 m | 0.08 m |
| 3 | 367 s, time limit | 508 m3 | 532 m3 | 89 m | 0.08 m |

What went wrong in the Corridor:

- **Stall, first batch run 2.** From about 91 s to 280 s the volume stayed at 273 m3. The drone hovered 0.35 m in front
  of the inflated edge of a box while the B-spline optimiser failed again and again (49 times in the run). It then got free.
- **Stall, second batch run 2.** From about 176 s the planner found no path in its roadmap (`[Astar]: No valid path`), at x = 38.6 m
  near the far end. The corridor was almost fully seen by then.
- **Contact, second batch run 3.** At 9 to 13 s the drone touched the wall behind its start; with the real mesh the gap is 0.00 m
  for about 2 s (the bounding rectangle gives -0.04 m). The code marks 1 m around the start as free
  (`dynamicExploration.cpp:593-595`) and this unseen wall is 0.43 m away, which probably explains it. Our region setting also
  allows goals close to that wall.

Secondary runs, one each, outside the criterion:

- Default command as uid 1000 (Office): 1180 m3 whole and 1056 m3 clipped at 305 s, t95 (whole) 257 s, no contact, exit code 1.
- Office with five walking people (`office_dynamic`): 1178 m3 whole, t95 262 s, no contact with walls, but **5 overlaps** of the
  drone's outline with a person's 0.5 m box (deepest 0.48 m). The people follow fixed paths, do not give way and have
  no physical body. We did not check whether the camera could see them. The paper gives no simulation numbers for this case.
- Repository settings (`SETTINGS=repo`, Office): slower, as expected from the narrower camera and lower yaw rate. 1038 m3 whole at
  305 s, t95 347 s, no contact.

Planning time: means of 0.15 to 0.47 s per run, maximum 0.87 s, on 2 shared CPUs. The paper gives 0.077 s on an Orin NX. This is
only indicative.

End of the nine-run batch:

```
[demo] maze, whole volume
[demo]   95% of the paper's volume in 3 of 3 runs, mean time 642 s (paper, full exploration: 712.3 s)
[demo]   trajectory until then 265 m (paper: 427.4 m)
[demo]   volume at 697 s: 2274 m3 (paper HIRE 2349, TARE 1655)
[demo]   C1 time ok, C2 length ok, C3 volume ok, C4 no contact ok
[demo] corridor, clipped volume
[demo]   95% of the paper's volume in 0 of 3 runs, mean time inf s (paper, full exploration: 244.8 s)
[demo]   trajectory until then 64 m (paper: 192.8 m)
[demo]   volume at 184 s: 516 m3 (paper HIRE 612, TARE 532)
[demo]   C1 time FAIL, C2 length FAIL, C3 volume FAIL, C4 no contact FAIL
[demo] same thresholds with the whole-map volume (as published in the paper's time): FAIL
[demo] RESULT: FAIL (clipped volume, the criterion fixed before the first run)
```

## Check of the NaN

Office world, start, take-off and exploration until 60 simulated seconds or the first NaN, 5 starts per version, 2 CPUs:

| Version | Starts with NaN | First NaN command | Repeated time stamps |
|---|---|---|---|
| Both modules unchanged | 5 of 5 | within 6 s after the start of planning | 1 to 4 until the end |
| Guard in `tracking_controller` only | 0 of 5 | - | 31 to 58 of about 4400 commands |
| Both guards (this image) | 0 of 5 | - | 36 to 57 of about 4300 commands |

After the NaN, the odometry of the simulated drone reads position 0 and velocity NaN, and the flight is lost. The
timers probably share a time stamp more easily on a slow computer, so other computers may see it less often. The guard in `flightBase.cpp` remains a precaution.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/Zhefan-Xu__CERLAB-UAV-Autonomy.git
cd Zhefan-Xu__CERLAB-UAV-Autonomy
docker build -t cerlab:demo .
docker run --rm --cpus=3 cerlab:demo          # Office, one run, about 7 minutes

# the nine runs of the table, about 80 minutes; <out> must be writable by uid 1000
docker run --rm --cpus=3 -e WORLDS="corridor office maze" -e RUNS=3 -e OUT_DIR=/out -v <out>:/out cerlab:demo
```

This first version ends with `RESULT: FAIL` and exit code 1, for the reason in the Summary. The version next to this log
prints each criterion with the same limits; its exit code only covers the working parts (every run finishes, and the
whole-map volume meets the limit of C3), and `STRICT=1` asks for all criteria. Its
default command was run once from a fresh clone: 1193 m3 whole and 1068 m3 clipped at 305 s, t95 (whole) 237 s, exit code 0. Other options: `WORLDS=office_dynamic`,
`SETTINGS=repo`. No GPU is needed.

## Limitations / notes

- Settings that differ from the repository: yaw rate 0.8 instead of 0.5 rad/s and camera 86 deg at 848x480 instead of 60 deg at
  640x480, both to follow Table I; map and region of the Corridor. The remaining parameters are the authors'.
- Three runs per world instead of ten. The baselines are quoted from the paper, so the claim of being better than them was not tested.
- The physical flights were not replicated. Navigation and inspection demos were not run.
- ENTER is pressed by a script. When the drone stands still for 4 s without a request it presses once more; this happened
  0 to 2 times per run, and 49 times in the stalled Corridor run 2.
- That the paper's volumes include the layer above the walls is an inference from the code history and from the totals
  (Office 1191 of 1203 m3).
- Contacts are checked in 2D with the bounding rectangle of the drone's mesh.
- The issues of the repository (open and closed) do not mention the NaN.
- The authors' parameter files changed after the paper: for example, on 2023-09-17 (0e3439f, branch `simulation`)
  `dynamic_exploration` had 0.5 m/s, a camera range of 4 m and a 90 m x 40 m map. We used today's files with Table I.

## Reviewer note (2026-12-24)

- Volumes, times to 95 % and trajectory lengths of the nine runs were recomputed from the recorded volumes and tracks: same values
  within 1 m3 and 1 m.
- The division by `deltaTime_` and the range of the published map were read in the source of the commits used. That the paper's
  volumes include the layer above the walls is an inference, not a fact.
- `trackingController.cpp:453` uses `prevPosError_` where `prevVelError_` seems intended. The open pull request 3 of
  `tracking_controller` already corrects it. The gain `velocity_d` is 0 in the parameter file, so it has no effect on these runs.
- The criterion was not met as written, so the result stays `partial`.
