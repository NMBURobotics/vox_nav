---
venue: IROS
year: 2022
repo: NMBURobotics__vox_nav
url: https://github.com/NMBURobotics/vox_nav
commit: 1d66004
paper: "Elevation State-Space: Surfel-Based Navigation in Uneven Environments for Mobile Robots"
languages: C++, Python
ros: ROS 2 Humble
upstream_docker: "Dockerfile broken (Foxy + VNC desktop + CUDA 11.4 install + casadi/ACADO from git, vcs-imports the foxy-era underlay; not tried: needs GPU/CUDA, Foxy EOL; superseded by humble code)"
replication_files: docker/Dockerfile.demo, docker/demo/run_demo.bash, docker/demo/plan_client.py, docker/demo/params.yaml
base_image: ros:humble
gpu_required: "no"
data: bundled (vox_nav_bringup/maps/uneven_world.pcd, 1.84 M points, 29 MB)
demo: map_manager_no_gps builds octomap + elevated surfels from uneven_world.pcd; planner_server with ElevationPlanner, SE2Planner, SE3Planner (OMPL PRMstar, 5 s) answers 5 fixed start/goal queries; paths are scored against the terrain
run_command: docker build -f docker/Dockerfile.demo -t osrr/nmburobotics__vox_nav:demo . && docker run --rm --name osrr_voxnav -e ROS_DOMAIN_ID=203 osrr/nmburobotics__vox_nav:demo
result: success
result_detail: "ElevationPlanner 4/5 queries solved (36-72 m paths, z spans up to 12 m, median 1.8 m above ground, 90% of poses on terrain, goal error <0.4 m); SE2 1/5 (approximate, stops 10 m short), SE3 1/5 (path tunnels under the terrain); RESULT: PASS"
fixes: build only msgs/utilities/map_server/planning (skip CUDA, casadi, ACADO, controllers); LIBRARY_PATH for bare -lompl (ros-humble-ompl in /opt/ros/humble/lib); OMPL_HAVE_FLANN=1 in ompl/config.h + libflann-dev (native planners include NearestNeighborsFLANN.h); restore FCL 0.5 octree semantics (free_threshold_log_odds) in FCL 0.7 header so log-odds-0 map/surfel voxels count as occupied
image_size: 3.37 GB
build_minutes: 5
work_minutes: 40
date: "2026-12-06"
---

## Summary

vox_nav is NMBU's ROS 2 navigation stack for uneven outdoor terrain; the IROS 2022 paper's
contribution is the **Elevation State Space** (OMPL state space whose valid states must sit on
"elevated surfels" fitted to the traversable ground of a point-cloud map) compared against
SE2/SE3 formulations. A CPU-only ROS 2 Humble image builds the four packages needed for planning
and runs a headless comparison on the bundled `uneven_world.pcd` (100 x 100 m, 0-16 m relief).
After fixing three toolchain rot issues (OMPL path, OMPL without FLANN, and a silent FCL 0.5 -> 0.7
semantics change that made the whole map "free"), ElevationPlanner solves 4/5 valley-to-hill
queries with paths that follow the ground (median 1.8 m above terrain = the surfel lift), while
the SE2 (fixed height) and SE3 plugins fail on most queries. This reproduces the paper's
qualitative claim. It does not reproduce the paper's numbers or benchmark tables.

## Repository

- Checkout: branch `humble`, `1d66004` (2024-06-23), shallow clone. The full history (blobless
  clone in scratch) shows the paper-era code on branch `foxy` (submission ~Feb/Mar 2022, e.g.
  `715597d` 2022-02-23). That version needs Foxy, cupoch/CUDA, Drake, ACADO and casadi. The Elevation
  state space was later refactored (2023-01-04 "LANDMARK COMMIT: Elevation SS -> RealVector state
  space"). In this checkout's `planner_benchmarking_node` only the SE2/Dubins/Reeds/SE3 spaces
  remain. I used the given checkout (humble) because it is the one in the folder and builds on a
  supported distro. No commit or tag marks the paper.
- Relevant code: `vox_nav_utilities/src/elevation_state_space.cpp` (state space, surfel sampler,
  OctoCost objective), `vox_nav_map_server/src/map_manager_no_gps.cpp` (PCD -> octomap, surfel
  fitting, traversability cost), `vox_nav_planning/src/plugins/{elevation,se2,se3}_planner.cpp`,
  `planner_server.cpp` (action `compute_path_to_pose`, start from TF `map->base_link`).
- Upstream `docker/Dockerfile`: `tiryoh/ros2-desktop-vnc:foxy`, installs CUDA 11.4, imports
  `underlay.repos` from the (now humble) default branch, builds casadi/ACADO. Kept untouched, not
  built (needs CUDA; GPU down; Foxy EOL).

## Steps

1. Read README, packages, params (`vox_nav_uneven_world_params.yaml`), planner plugins. Found
   `map_manager_no_gps` (no robot_localization/GPS needed) and that ElevationPlanner, SE2Planner and
   SE3Planner only need msgs/utilities/map_server/planning (no casadi/ACADO/CUDA).
2. `docker/Dockerfile.demo` on `ros:humble` with apt deps (pcl_ros, octomap, ompl, libfcl-dev,
   robot_localization, rviz_default_plugins, vision_msgs, ...); colcon `--packages-up-to
   vox_nav_planning vox_nav_map_server`, 3 workers.
   - Build 1: `/usr/bin/ld: cannot find -lompl` (vox_nav_utilities links `ompl` by name). Fix:
     `ENV LIBRARY_PATH=/opt/ros/humble/lib:...` (upstream copied libompl to /usr/local/lib).
   - Build 2: `NearestNeighborsFLANN.h: #error FLANN is not available` (ros-humble-ompl 1.7 built
     without FLANN; CostTrustKinoPlanner includes it). Fix: `libflann-dev` + flip
     `OMPL_HAVE_FLANN` to 1 in `/opt/ros/humble/include/ompl-1.7/ompl/config.h` (header-only use).
   - Build 3 OK (~5 min).
3. Demo v1: `run_demo.bash` + `plan_client.py` (start given by a static TF, goal by the action;
   each path checked against a 0.5 m max-z height grid of the PCD).
   - `set -u` broke `setup.bash` (AMENT_TRACE_SETUP_FILES unbound) -> removed.
   - `ros2 run` wrappers did not stop the previous planner_server ("more than one action server").
     Fix: run the executables directly and kill + wait.
   - ElevationPlanner: every query `PRMstar: Skipping invalid start state` (start snapped to a
     surfel 1.8 m above flat ground). SE2Planner: paths at z=1.5 m running 13 m *inside* hills.
     Cause: the map server writes voxels with `setNodeValue(..., max(0, cost))` = log-odds 0. FCL
     0.5 (Ubuntu 20.04, the Foxy era) treats probability 0.5 as occupied. Jammy's FCL 0.7 sets
     `free_threshold_log_odds = 0`, so those voxels are "free" and skipped by the octree
     collision. The whole terrain became transparent, and the "must touch a surfel" test of the
     Elevation space never passed. Fix (in the image only): sed `free_threshold_log_odds = -1e9` in
     `/usr/include/fcl/geometry/octree/octree-inl.h` (header-only template compiled into vox_nav),
     which restores the FCL 0.5 behaviour.
4. Demo v2 (rebuild ~5 min): ElevationPlanner 4/5 solved, SE2 1/5, SE3 1/5. Replaced my first,
   too strict pass check (minimum clearance >= 0 on every pose; B-spline smoothing and coarse
   motion checks give a few poses below the max-z grid) with the share of poses 0-3.6 m above
   the terrain. SE3 start/goal z was set to terrain+1.8, but upstream `getCurrentPose`
   hard-codes the start z to 0.5 m (`tf_helpers.cpp`), so SE3 starts are invalid wherever the
   ground is above ~0.1 m.

## Result

`docker run --rm --name osrr_voxnav -e ROS_DOMAIN_ID=203 osrr/nmburobotics__vox_nav:demo`
(host load average ~8-9 from parallel replications; total 122 s wall, of which ~50 s map server
surfel/octomap construction on 1.84 M points):

```
[client] ElevationPlanner q0 {"start": [0.0, 0.0], "goal": [30.0, 30.0], "solved": true, "poses": 49, "len3d": 46.1, "zmin": 2.35, "zmax": 14.72, ...}
[client] ElevationPlanner q1 {"start": [0.0, 0.0], "goal": [-30.0, 20.0], "solved": false}   # "Skipping invalid goal state" (no traversable surfel at goal)
...
[demo] plugin            solved    len2d    len3d  z_range clr_median  on_terrain[%]
[demo] ElevationPlanner    4/5      54.5     55.5      6.8       1.80           89.8
[demo] SE2Planner          1/5      27.5     27.5      0.0       1.05          100.0
[demo] SE3Planner          1/5      68.1     70.0      6.3      -1.90            0.0
[demo] (on_terrain = share of path poses 0..3.6 m above the terrain surface; surfels are lifted 1.8 m)
[demo] PASS criterion: ElevationPlanner solves >= 4/5 queries and >= 80% of its path poses are on the terrain
[demo] RESULT: PASS
```

Per path, ElevationPlanner: len3d 46.1 / 36.3 / 72.2 / 67.5 m, z from 2.1 to 14.7 m, median
clearance 1.78-1.83 m, 84-98% of poses on the terrain, final position within 0.07-0.36 m of the goal.
SE2Planner: 4 starts invalid (the fixed z=1.5 m box intersects the ground). Its one "solved" path is an
approximate solution that ends 10.4 m short of the goal. SE3Planner: 4 starts invalid (start z
hard-coded to 0.5 m). Its one path runs mostly below the terrain surface (median -1.9 m),
because the surface-only octomap plus coarse motion checking lets free 3D paths pass through hills.

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/NMBURobotics__vox_nav.git
cd NMBURobotics__vox_nav
docker build -f docker/Dockerfile.demo -t osrr/nmburobotics__vox_nav:demo .
docker run --rm --name osrr_voxnav -e ROS_DOMAIN_ID=203 osrr/nmburobotics__vox_nav:demo
# options: -e PLUGINS="ElevationPlanner OptimalElevationPlanner" -e PLANNER=RRTstar -e PLANNER_TIMEOUT=10
# per-run logs/JSON: -v $PWD/out:/tmp/vox_nav_demo
```

## Limitations / notes

- CPU only (the GPU was down). No part of the planning stack needs CUDA. CUDA appears only in
  the upstream Docker image and the archived cupoch/fast_gicp localisation code.
- The code is the 2024 humble branch, not the 2022 paper snapshot (no tag marks the paper; the
  foxy-era tree needs CUDA/cupoch/Drake). The Elevation state space was refactored after
  publication (SO2 x R^4 with a velocity dimension), so this is the current implementation of
  the method, not the exact paper code.
- The demo is a qualitative state-space comparison on 5 hand-picked queries with one OMPL planner
  (PRMstar, 5 s). It is not the paper's benchmark (many planners, repeated runs, Gazebo/real
  maps), and no paper numbers were compared. SE2/SE3 behaviour reflects the upstream plugins'
  conventions (SE2 fixed z = 1.5 m from the params; SE3 start z hard-coded to 0.5 m) rather than
  tuned baselines.
- The FCL threshold patch is necessary on Ubuntu 22.04. Without it, every planner silently
  ignores the map (paths cross hills), and ElevationPlanner never finds a valid state. Upstream
  users of the humble branch with Jammy's libfcl 0.7 would hit the same problem.
