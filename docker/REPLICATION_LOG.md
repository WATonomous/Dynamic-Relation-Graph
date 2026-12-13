---
venue: ICRA
year: 2022
repo: WATonomous__DRG
url: https://github.com/WATonomous/DRG
commit: 7f26add
paper: "DRG: A Dynamic Relation Graph for Unified Prior-Online Environment Modeling in Urban Autonomous Driving"
languages: C++, CMake (Python 2 demo driver added)
ros: ROS 1 Melodic
upstream_docker: Dockerfile.drg not run (clones the private WATonomous map_data repo with embedded credentials)
replication_files: docker/Dockerfile.demo, docker/demo/run_demo.sh, docker/demo/drg_demo.py, docker/demo/make_map.py
base_image: ros:melodic-ros-core
gpu_required: "no"
data: synthetic (200 m two-lane Lanelet2 map generated at run time; the paper's maps are private)
demo: env_model + lanelet_service + destination bridge on a synthetic map; pedestrian, occupancy blockage and stop sign observations are injected and the reference line is checked
run_command: docker build --progress=plain -t osrr/watonomous__drg:demo -f docker/Dockerfile.demo . && docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void osrr/watonomous__drg:demo
result: partial
result_detail: "5/5 phases PASS on synthetic map: ref line end 65 m -> 20 m with crossing pedestrian, back to 65 m after track pruned, blocked lanelet rerouted 4 -> 5 lanelets via left lane, stop sign cuts ref line at 49 m; paper's maps, stress tests and vehicle runs not reproducible"
fixes: build without private map repo, icmaker and liblanelet; Autoware lanelet2_extension pinned to 1.14.0; rosdep --include-eol-distros; skip rosdep keys hdmap_processing and geographiclib (resolves to libgeographiclib-dev, missing on 18.04; libgeographic-dev installed instead); synthetic Lanelet2 map and observation driver written for the demo
image_size: 1.36 GB
build_minutes: 3
work_minutes: 40
date: "2026-12-13"
---

## Summary

DRG (the `pp_env_model` ROS 1 package) builds on ROS Melodic in Docker and runs
headless. The maps used in the paper are in WATonomous' private GitLab
(`git.uwaterloo.ca/WATonomous/map_data`), so the demo generates a synthetic
200 m two-lane Lanelet2 map. It runs the three upstream nodes and feeds them
simulated online observations: a crossing pedestrian, an occupancy grid that
blocks a lane, and a stop sign. Each observation changes the published
reference line as the method intends: it stops for the pedestrian, recovers
after the track dies, reroutes around the blocked lanelet and stops at the stop
line. The paper's evaluation cannot be rerun: the simulated decision-complexity
stress tests are not in the repo, and the deployment used the WATonomous
vehicle and private maps. Result: **partial**.

## Repository

- `src/pp_env_model`: the DRG package (C++17, Lanelet2, roscpp). Nodes are
  `env_model`, `lanelet_service` and `rviz_lanelet_destination_bridge`. It has
  custom regulatory elements (pedestrian, stop sign) and custom "wato" traffic
  rules (blocked lanelets and turn-restriction signs are impassable).
- `src/ros_msgs`: WATonomous message packages.
- `docker/Dockerfile.drg` + `docker-compose.yaml`: upstream image based on
  `ros:melodic-ros-core`. It clones Autoware-AI/common, icmaker and liblanelet,
  and the private map repo using credentials embedded in the Dockerfile.
- There are no tests, no benchmark scripts and no bundled maps. The README only
  points to the project wiki.

## Steps

1. Read the sources. The DRG logic is in `env_model.cpp`, `routing.cpp` and `env_model_utils.cpp`. The
   `lanelet_service` node loads `$MAPS_DIR/osm/<name>.osm`. The map name comes from `/carla/town`, and
   the UTM projector origin comes from `/map_origin/{lat,lon}`, so any Lanelet2 OSM map can be served.
2. Upstream Dockerfile: not built. It clones the private WATonomous map repository using an access
   token embedded in the file. That clone was not attempted (the access was refused by the session's
   permission policy, and the data is private in any case). Its other source clones, icmaker and
   liblanelet, are not used by `pp_env_model`.
3. Wrote `docker/Dockerfile.demo` (from `ros:melodic-ros-core`). The Melodic apt repo still works.
   Installed `ros-melodic-lanelet2`, `lanelet2-python`, `astuff-sensor-msgs`, `autoware-lanelet2-msgs`
   and `autoware-msgs`. `lanelet2_extension`, `autoware_build_flags` and `amathutils_lib` are built
   from Autoware-AI/common tag 1.14.0, because `lanelet2_extension` has no Melodic binary.
   Build settings: `docker build --cpuset-cpus=0-2` and `catkin build -j3 -p1`. The demo runs with
   `--cpus=3 -e NVIDIA_VISIBLE_DEVICES=void`.
4. Build 1 failed:
   `amathutils_lib: Could not find a package configuration file provided by "roslint"`.
   Fix: added `rosdep install` as upstream does.
5. Build 2 failed: `pp_env_model: Cannot locate rosdep definition for [hdmap_processing]` and
   `apt: Failed to detect successful installation of [libgeographiclib-dev]`. The current rosdistro
   maps `geographiclib` to a package name that does not exist on Ubuntu 18.04.
   Fix: `--skip-keys "hdmap_processing geographiclib"`, with `libgeographic-dev` installed explicitly.
6. Build 3: all 10 catkin packages succeeded (about 70 s of compilation).
7. Demo:
   - `make_map.py` uses the lanelet2 Python bindings to write a 2-lane by 4-segment map (8 lanelets,
     dashed lane divider) with a UTM projector.
   - `run_demo.sh` starts roscore, sets `/carla/town=drg_demo` and `/map_origin`, and runs
     `roslaunch pp_env_model lanelet_and_model.launch`.
   - `drg_demo.py` publishes the static TF odom->base_link and `/navsat/odom` with the ego at (5,-1.75),
     plus the destination "190,-1.75". It then checks `/path_planning/ref_line` in five phases.
   - It passed on the first run.
   - The node log excerpt was empty because `output=screen` goes through roslaunch's buffered stdout.
     I switched the excerpt to `rosout.log`.
8. Final build and run: PASS 5/5 in about 13 s wall time. The image runs as non-root user `drg`.

## Result

```
[make_map] wrote /tmp/drg_demo.ViOKiY/maps/osm/drg_demo.osm with 8 lanelets
[demo] baseline    OK    ref={"end_y": -1.75, "end_x": 65.0, "max_left_dev": 5.25, "n_points": 154, "start_x": -10.0, "max_right_dev": 1.75, "ahead_frac_left_lane": 0.0}
[demo] pedestrian  OK    ref={"end_y": -1.75, "end_x": 20.0, "max_left_dev": 5.25, "n_points": 62, "start_x": -10.0, "max_right_dev": 1.75, "ahead_frac_left_lane": 0.0}
[demo] ped_gone    OK    ref={"end_y": -1.75, "end_x": 65.0, "max_left_dev": 5.25, "n_points": 154, "start_x": -10.0, "max_right_dev": 1.75, "ahead_frac_left_lane": 0.0}
[demo] blockage    OK    ref={"end_y": 1.75, "end_x": 65.0, "max_left_dev": 1.75, "n_points": 155, "start_x": -10.0, "max_right_dev": 5.25, "ahead_frac_left_lane": 1.0}
[demo] stop_sign   OK    ref={"end_y": 1.75, "end_x": 49.0, "max_left_dev": 1.75, "n_points": 122, "start_x": -10.0, "max_right_dev": 5.25, "ahead_frac_left_lane": 1.0}
[demo] RESULT: PASS (5/5 phases OK)
----- env_model / lanelet_service messages (from rosout.log) -----
INFO /lanelet_service Success
INFO /env_model Found path to destination with 4 lanelets
INFO /env_model Found path to destination with 4 lanelets
INFO /env_model Routing graph rebuilt with8 lanelets.
INFO /env_model Found path to destination with 5 lanelets
```

What each phase shows:

- **Baseline:** the route follows the right lane, and the reference line runs from the 15 m look-back
  to the 60 m look-ahead (x = -10 to 65).
- **Pedestrian:** the tracked pedestrian crosses at x = 30. It becomes a `PedRegElem` on the
  conflicting lanelets, and the reference line now ends 10 m before the crossing (x = 20).
- **Ped gone:** after the track stops, `pruneDeadTracks` removes the element and the reference line
  returns to x = 65.
- **Blockage:** a fully occupied grid at x = 60 to 65 on the right lane makes `lateral_shift` mark
  that lanelet `blocked_by_occupancy`. The routing graph is rebuilt and the route grows from 4 to 5
  lanelets through a lane change. The reference line is now in the left lane (y = +1.75).
- **Stop sign:** a stop sign detected at (40,-5.5) becomes a `StopSignRegElem` on the ego lanelet and
  the lanelet beside it. The reference line stops 1 m before the lanelet end (x = 49).

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/WATonomous__DRG.git
cd WATonomous__DRG
docker build --progress=plain -t osrr/watonomous__drg:demo -f docker/Dockerfile.demo .
docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void osrr/watonomous__drg:demo
# keep the map, ROS logs and JSON results:
docker run --rm -e DEMO_OUT=/out -v <outdir>:/out osrr/watonomous__drg:demo
```

## Limitations / notes

- The paper's maps are private (WATonomous GitLab), so the demo uses a synthetic map. The paper's
  results cannot be reproduced from this repo:
  - the simulated stress tests of decision-making complexity (no scripts or scenarios are released);
  - the deployment on the WATonomous research vehicle.
- Not exercised by the demo:
  - traffic-light state handling (`trafficLightDetectionCallback`, `nextTrafficLight`);
  - intersection turn-restriction signs (these need lanelets with `turn_direction` attributes).
- `PedRegElem` objects created through the Lanelet2 factory do not initialise `_last_seen_time`, so a
  pedestrian is pruned within 1 s unless its track keeps being updated. The demo publishes the track
  at 5 Hz. This is an upstream quirk and was left unchanged.
- roslaunch prints "the rosdep view is empty". It is harmless.
- `ROS_DOMAIN_ID=52` was passed but has no effect in ROS 1. The demo uses a private roscore inside the
  container (port set by `ROS_MASTER_PORT`).
- Resources: all builds used `--cpuset-cpus=0-2` and `catkin -j3`, and every run used `--cpus=3`. CPU
  only.
