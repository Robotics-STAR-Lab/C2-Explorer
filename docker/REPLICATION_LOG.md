---
venue: IROS
year: 2026
repo: Robotics-STAR-Lab__C2-Explorer
url: https://github.com/Robotics-STAR-Lab/C2-Explorer
commit: fd1c76a
paper: "C2-Explorer: Contiguity-Driven Task Allocation with Connectivity-Aware Task Representation for Decentralized Multi-UAV Exploration"
languages: C++, C
ros: ROS 1 Noetic
upstream_docker: none
replication_files: Dockerfile, docker/run_demo.sh, docker/monitor.py
base_image: osrf/ros:noetic-desktop-full
gpu_required: optional
data: bundled (open_plan_office, cubicle_office, octa_maze .pcd maps in src/MARSIM/map_generator/resource)
demo: "headless README Quick Start: MARSIM with 4 UAVs in the Open-plan Office, GPU LiDAR renderer via Xvfb + VirtualGL/EGL, exploration triggered by a /move_base_simple/goal message, run until every UAV goes IDLE -> FINISH; exploration time, path length, flight speed and coverage compared with Table II"
run_command: docker build --progress=plain -t osrr/robotics-star-lab__c2-explorer:demo . && docker run --rm --name osrr_c2explorer --cpus=3 --gpus all -e NVIDIA_DRIVER_CAPABILITIES=all -e ROS_DOMAIN_ID=30 [-e TRIALS=2] osrr/robotics-star-lab__c2-explorer:demo
result: partial
result_detail: "Open-plan Office, 4 UAVs, 3 CPUs: 3 of 4 trials explored to completion (all UAVs IDLE->FINISH) in 97.4 / 78.1 / 113.2 s, 405 / 351 / 323 m odometry path (traj_server 437 / 349 / 525 m), 1.54-1.64 m/s, 86-87% of ground-truth voxels seen; paper Table II 43.0 +- 2.0 s, 243.9 +- 8.2 m, 1.82 m/s; 4th trial: exploration_node_4 segfault in SDFMap::inputPointCloud; simulated UAVs fell to the floor in 3 of 4 trials; [demo] RESULT: FAIL (time limit 64.5 s) in every trial"
fixes: dead snapshots.ros.org apt source removed; NLopt 2.7.1 built from source; LKH-3.0.6 binary (README requirement, author server down) from the Internet Archive copy with sha256 check; OpenGL 4.6 LiDAR renderer run under Xvfb + VirtualGL 3.1.1 EGL on the NVIDIA GPU; RViz 2D Nav Goal trigger replaced by a goal publisher after a 10 s settle; own monitor for time, path, speed and coverage (the repo has no evaluation script)
image_size: 4.8 GB
build_minutes: 6
work_minutes: 105
date: "2026-12-20"
---

## Summary

C²-Explorer builds cleanly on ROS Noetic with no source changes once NLopt 2.7.1 and the LKH-3.0.6
binary (both README requirements) are installed. The README's Quick Start scene (Open-plan Office,
4 UAVs, MARSIM with Livox MID360 LiDARs) runs headless and explores the office: each UAV builds the
connectivity graph, the host solves the ACVRP with LKH and dispatches tasks, and the UAVs fly
B-spline trajectories until no frontier is left. The run uses the upstream GPU LiDAR renderer under
Xvfb + VirtualGL/EGL, with 3 CPUs.

The numbers are far from the paper. Three of four trials finished. Their exploration times were
78–113 s against 43.0 ± 2.0 s in Table II, and their total paths were 323–405 m against 243.9 ± 8.2 m.
The fourth trial lost one planner to a segmentation fault in `SDFMap::inputPointCloud`. In three of
the four trials at least one simulated UAV lost height and fell to the floor. The pre-registered
criterion (all UAVs finish, time ≤ 1.5 × 43.0 s = 64.5 s, coverage ≥ 85 %) failed in every trial.
The exploration-time part is what failed. The 3-CPU limit (the paper used an i5-12400F with 6
cores and 12 threads) is a likely cause, but this is not confirmed (see Limitations).

## Repository

- ROS 1 catkin workspace: `src/swarm_exploration` (C²-Explorer planner, built on RACER/FUEL) and
  `src/MARSIM` (simulator). Main code: `exploration_manager/src/c2_exploration_fsm.cpp`
  (FSM plus the meeting/commit task dispatch) and `c2_exploration_manager.cpp` (task units and the
  ACVRP cost matrix). The ACVRP is solved by calling `/usr/local/bin/LKH`
  (`utils/lkh_mtsp_solver/src2/mtsp_node.cpp:58`).
- Three bundled maps with launch files: `open_plan_office.launch`, `cubicle_office.launch` and
  `octa_maze.launch` (`drone_num`, default 4).
- No Dockerfile, no evaluation script, no trial logs or reference results.
- `single_drone_exploration.xml` defaults to `use_gpu=true`, which starts MARSIM's
  `opengl_render_node`. That node opens a hidden GLFW window with an OpenGL 4.6 core context
  (`local_sensing/include/opengl_sim.hpp:284-297`). With `use_gpu=false` the CPU
  `pcl_render_node` is used instead.

## Steps

1. Read the paper (arXiv 2603.07699). **Target:** Table II, Open-plan
   Office, 4 UAVs, C²-Explorer: 43.0 ± 2.0 s exploration time, 243.9 ± 8.2 m total path,
   1.82 ± 0.06 m/s, 10 trials. Table III repeats 43.0 s / 243.9 m. **Pass criterion, written
   before the first run:** all 4 UAVs reach IDLE→FINISH, exploration time ≤ 64.5 s
   (1.5 × 43.0 s), and coverage ≥ 85 % of the ground-truth occupied voxels. Path length and
   speed are reported but not used for the pass. The script also holds the Table II times for
   the other map and UAV-count settings (`MAP`, `DRONES`).
2. `Dockerfile` on `osrf/ros:noetic-desktop-full`. The first build failed at `apt-get update`:
   `snapshots.ros.org/noetic/final ... 403 Forbidden`. That apt source is now removed, since all
   the ROS packages needed are already in the image. NLopt 2.7.1 is built from source, then
   `catkin_make -j3 -l3`, which built without errors (138 s).
3. First run, CPU renderer (`use_gpu:=false`, `-e NVIDIA_VISIBLE_DEVICES=void`). Two problems:
   - `sh: 1: /usr/local/bin/LKH: not found` → `Fail to solve ACVRP`. The README's LKH-3.0.6
     tarball server (akira.ruc.dk) timed out. The Dockerfile now tries it first, then falls back
     to the Internet Archive copy (`web.archive.org/web/2023id_/...LKH-3.0.6.tgz`, sha256
     `a96bb567…bd94`, checked in the build), and builds `/usr/local/bin/LKH`.
   - The trigger came 3 s after WAIT_TRIGGER, before the first scans: `No coverable frontier`
     → `WAIT_TRIGGER to FINISH`. The monitor now waits 10 s after every FSM is in WAIT_TRIGGER
     and odometry is flowing.
4. Second run, CPU renderer, with LKH: three UAVs diverged in about 11–15 s (odometry NaN,
   z down to −359 m) and one never moved. The container sat at 300 % CPU. The four CPU
   `pcl_render_node`s, four planners and 200 Hz dynamics/controllers do not fit in 3 CPUs.
   I switched to the upstream default GPU renderer: Xvfb + VirtualGL 3.1.1 (`vglrun`,
   `VGL_DISPLAY=egl`) and `--gpus all -e NVIDIA_DRIVER_CAPABILITIES=all`. The upstream launch
   file is then used unchanged. The CPU path is kept as `RENDER=cpu`.
5. Third run (GPU): the UAVs fly at about 1.7 m/s. The monitor's finish rule was wrong: IDLE is
   not terminal, because idle UAVs are woken by `optMsgCallback` (`Drone 3 from IDLE to
   PLAN_TRAJ`). The monitor now records a UAV's end time as its last IDLE entry, confirmed by
   IDLE→FINISH 5 s later (`c2_exploration_fsm.cpp:157-165`). FINISH ignores further task
   messages (`:1136`, `:1437`).
6. Fourth run (2 trials) and fifth run (2 trials, with the final monitor, which also detects dead nodes
   and parses traj_server's own per-UAV `[time, length, vel, energy]` report,
   `plan_manage/src/traj_server.cpp:318-322`). Results below.

Build and run limits: every container ran with `--cpus=3`; NLopt, LKH and catkin were built with
at most 3 jobs (`-j3`, `catkin_make -j3 -l3`). The GPU was 30–31 °C before each run.

## Result

Open-plan Office, 4 UAVs, GPU LiDAR renderer, `--cpus=3` (fourth and fifth runs; numbers from the run logs):

```
[trial] open_plan_office_4uav_trial1 FAIL: finished=4/4 time=97.4 s (limit 64.5) total_path=405.2 m (per drone 132.5/89.3/89.3/94.2) mean_flight_vel=1.54 m/s coverage=87.0% of 15162 GT voxels (min 85%) drone_finish_s=97.4/57.2/61.4/61.6 crashed=none
[trial] open_plan_office_4uav_trial2 FAIL: finished=3/4 time=300.1 s (limit 64.5) total_path=124.8 m (per drone 3.0/81.3/27.8/12.7) mean_flight_vel=2.19 m/s coverage=80.7% of 15162 GT voxels (min 85%) drone_finish_s=45.0/55.2/72.2/- crashed=1,3,4
[demo] RESULT: FAIL (0/2 trials passed)
---- fifth run (final scripts)
[trial] open_plan_office_4uav_trial1 FAIL: finished=4/4 time=78.1 s (limit 64.5) total_path=350.5 m (per drone 110.2/96.8/88.0/55.4) mean_flight_vel=1.64 m/s coverage=86.3% of 15162 GT voxels (min 85%) drone_finish_s=78.1/75.9/47.9/32.8 crashed=2 died=none; traj_server time/length per drone: 1:72.1s/118.9m 2:71.7s/101.6m 3:47.0s/70.1m 4:32.8s/58.2m (max time 72.1 s, total length 348.8 m)
[trial] open_plan_office_4uav_trial2 FAIL: finished=4/4 time=113.2 s (limit 64.5) total_path=323.2 m (per drone 106.7/53.8/84.6/78.0) mean_flight_vel=1.60 m/s coverage=87.3% of 15162 GT voxels (min 85%) drone_finish_s=89.4/72.5/113.2/56.7 crashed=2,3 died=none; traj_server time/length per drone: 1:75.3s/131.6m 2:64.9s/113.7m 3:112.2s/197.4m 4:49.7s/82.7m (max time 112.2 s, total length 525.3 m)
[demo] RESULT: FAIL (0/2 trials passed)
```

Fourth-run trial 1 traj_server report (from the run logs): 91.1 s / 144.9 m, 56.4 s / 93.4 m,
53.6 s / 92.0 m and 60.6 s / 106.6 m (total 437 m).

| Open-plan Office, 4 UAVs | Paper (Table II, 10 trials) | Ours (3 completed trials) |
| --- | --- | --- |
| Exploration time (s) | 43.0 ± 2.0 | 97.4, 78.1, 113.2 (monitor); 91.1, 72.1, 112.2 (traj_server max) |
| Total path length (m) | 243.9 ± 8.2 | 405.2, 350.5, 323.2 (odometry, cut at crashes); 437, 349, 525 (traj_server) |
| Flight velocity (m/s) | 1.82 ± 0.06 | 1.54, 1.64, 1.60 |
| Coverage of GT voxels | – (Fig. 4 curves reach 100 %) | 87.0 %, 86.3 %, 87.3 % |
| Trials completed | 10/10 | 3/4 (one planner segfault) |

Other observations:
- Exploration planning took 0.445 s on average (median 0.407 s, max 1.69 s, 128 calls), and
  connectivity-graph construction 0.278 s on average (max 1.48 s). From fifth-run trial 1.
- The ACVRP with LKH ran 10 times in fifth-run trial 1, with no LKH failures in the fifth run.
- Segfault (fourth-run trial 2, `[quad_4/exploration_node_4-26] process has died [... exit code -11`):
  the stack ends in `c2_expl::MapROS::cloudOdomCallback` → `c2_expl::SDFMap::inputPointCloud`
  (in the run logs).
- "Crashed" means the UAV's odometry went below z = 0 or turned NaN: the simulated UAV lost
  height and fell through the floor (for example fifth-run trial 2, UAV 2 at z = 0.013 m at
  t = 46.6 s). Its path is cut at that point, so the odometry totals of those trials are too low.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/Robotics-STAR-Lab__C2-Explorer.git
cd Robotics-STAR-Lab__C2-Explorer
docker build --progress=plain -t osrr/robotics-star-lab__c2-explorer:demo .
# GPU LiDAR renderer (upstream default), 3 CPUs, 2 trials, keep the logs in <out>
docker run --rm --name osrr_c2explorer --cpus=3 --gpus all -e NVIDIA_DRIVER_CAPABILITIES=all \
    -e TRIALS=2 -e OUT_DIR=/out -v <out>:/out osrr/robotics-star-lab__c2-explorer:demo
# other scenes / team sizes: -e MAP=cubicle_office|octa_maze -e DRONES=2|3|4
# CPU-only renderer (too slow on 3 CPUs here): -e RENDER=cpu -e NVIDIA_VISIBLE_DEVICES=void
```

`<out>` must be writable by UID 1000 (the image's `demo` user). Each trial writes
`<label>.launch.log`, `<label>.result` and `<label>.traj.csv` (per-UAV odometry).

## Limitations / notes

- **CPU budget.** The paper ran on an i5-12400F (6 cores / 12 threads). Here the container was
  limited to 3 CPUs, as this replication host requires, and was saturated (≈300 %). Planning
  took 0.4–0.5 s per call. Are the long times, the detours (paths 1.3–2.2 × the paper's) and
  the UAVs falling caused by starved planners and 200 Hz controllers? Not confirmed: no run
  with more CPUs was allowed.
- The CPU LiDAR renderer path exists (`RENDER=cpu`) but did not work on 3 CPUs: UAVs diverged
  within 15 s. A CPU-only replication is therefore not shown.
- Exploration time is wall-clock ROS time from the trigger to the last UAV's final IDLE entry.
  The paper does not define its stopping rule. traj_server's own per-UAV flight times (end of
  the last trajectory) are reported beside it and give similar values.
- Coverage is my own metric: ground-truth occupied voxels (0.2 m, inside the map yaml box) that
  appeared in a UAV's simulated LiDAR cloud within 10 m. Some voxels (inside walls, behind
  furniture) can never be seen, so 100 % is not reachable. The 85 % threshold was set before the
  first run and was met in every completed trial. The paper's coverage curve is not numerically
  comparable.
- Only the Open-plan Office with 4 UAVs was run (4 trials, against 10 in the paper). The other
  scenes, team sizes, ablations (Table III, Fig. 5) and baselines (RACER, FAME) were not run.
- The 10 s settle time before the trigger stands in for an operator waiting in RViz. It is my
  choice; a 3 s wait made the FSMs finish at once with no frontier.
- LKH-3.0.6 comes from the Internet Archive because the author's server timed out. The sha256 is
  pinned to that copy; it was not compared with an official checksum.
- No upstream file was changed; all additions are new files (`Dockerfile`,
  `docker/`).

## Reviewer note (2026-12-20)
- **Checks:**
  - The fourth and fifth runs each print `[demo] RESULT: FAIL (0/2 trials passed)`, under a criterion fixed beforehand.
  - A segfault is logged in the run logs.
  - README.md:73-77 requires LKH from akira.ruc.dk.
- **Partial is right:**
  - The authors' unmodified planner explored the office to completion in 3/4 trials, with coverage of 86-87 %.
  - Time (78-113 s vs 43.0 s) and path length (323-405 m vs 243.9 m) miss Table II.
  - UAVs fell in 3/4 trials and one planner segfaulted.
- **Do not assert a cause upstream:** the 3-CPU limit, against the paper's 12 threads, may explain the misses, but this is unconfirmed. The LKH tarball came from an Internet Archive copy, and its sha256 has not been checked against an official checksum.
