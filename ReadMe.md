# Distributed and Communication-aware Memory-based RRT (DCTM-RRT) Exploration for Distributed Multi-Robot Exploration

## Purpose

DCTM-RRT (Distributed and Communication-aware Temporal Memory-based RRT) is a distributed, RRT-based frontier exploration strategy for multi-AGV (autonomous ground vehicle) fleets exploring unknown environments. Instead of requiring a centralized decision-maker or a fully merged map, each robot shares only its pose, goal, and detected frontier points with its neighbors. This keeps the exploration strategy robust and effective even over limited or intermittent communication, where approaches that depend on continuous map-sharing degrade or fail.

A short video about DCTM-RRT Exploration

[![DCTM-RRT Exploration](https://img.youtube.com/vi/25WxFzmi4Rw/0.jpg)](https://www.youtube.com/watch?v=25WxFzmi4Rw  "DCTM-RRT Exploration")


## Main modules developed in this repository

- **`dctmrrt_exploration`** — The core of DCTM-RRT. RRT-based global and local frontier detectors, a distributed frontier filter (Voronoi-like frontier partitioning), a distributed goal assigner with a temporal-memory-weighted cost function, a stuck-recovery mechanism, and odometry-tracking utilities.
- **`relative_transform`** — Computes the relative pose between two robots from their local odometry and each robot's known initial pose, without relying on a merged map or a shared TF tree. This is the mechanism that lets each AGV interpret a neighbor's position and frontiers in its own local frame.
- **`BroadcastOdom`** — Republishes each robot's odometry as a lightweight shared position topic, which `relative_transform` and the exploration nodes consume to keep track of neighboring AGVs.
- **`ros_multi_tb3`** — Gazebo simulation assets: launch files, TurtleBot3 URDFs, worlds, navigation/SLAM parameters, and robot-pair communication-range scripts for simulating fleets of 1–5 TurtleBot3 robots.
- **`map_merge`** — Third-party package ([multirobot_map_merge](http://wiki.ros.org/multirobot_map_merge) by Jiri Horner), included only as a dependency of some simulation launch files; DCTM-RRT itself does not require map merging to function.

## Repository layout: two workspaces

This repository ships **two separate catkin workspaces**, each with its own `src/`, depending on what you need:

- **[exploration_module](exploration_module)** — Just the DCTM-RRT exploration stack (`dctmrrt_exploration`, `relative_transform`, `BroadcastOdom`). Use this if you already have your own robot/simulation setup and only want to integrate the exploration strategy itself.
- **[simulation_with_exploration](simulation_with_exploration)** — The full stack: the same exploration packages plus `ros_multi_tb3` (Gazebo simulation) and `map_merge`. Use this to reproduce the simulated multi-robot exploration runs described in the paper, end to end.

## Installing the modules

Both workspaces are built with `catkin_make`. Pick whichever workspace matches your needs.

### Requirements

- ROS (tested on Melodic/Noetic)
- For `simulation_with_exploration` only: `turtlebot3`, `turtlebot3_gazebo`, `turtlebot3_simulations`, `gmapping`, the ROS `navigation` stack, and `multirobot_map_merge`'s dependencies (OpenCV via `image_geometry`)
- Python 3 and `rospy` (ROS Noetic ships Python 3 only)

### Build

```sh
# exploration only
cd exploration_module
catkin_make
source devel/setup.bash
```

```sh
# full simulation + exploration
cd simulation_with_exploration
catkin_make
source devel/setup.bash
```

### Running the full simulation

From `simulation_with_exploration`, launch the Gazebo world and the exploration stack together, e.g. for two robots:

```sh
roslaunch ros_multibot duo_house.launch
roslaunch dctmrrt_exploration duo_tb3_exploration.launch
```

(substitute `trio`/`quad`/`quin` for 3/4/5 robots.) Once Gazebo and rviz are up, exploration doesn't start until the frontier detectors receive a starting point. In the rviz window, use the **Publish Point** toolbar button and click once anywhere on the map. Both the global and local RRT frontier detector nodes subscribe to that same `/clicked_point` topic and each only wait for a single point, so **one click starts exploration for every robot in the fleet**.

See each package's README/launch files for available robot-count variants (solo/duo/trio/quad/quin) and parameters.

## Installing without the whole system: Docker

If you don't want to install ROS, Gazebo, and all simulation dependencies on your own machine, a ready-to-run container is provided instead, built from `simulation_with_exploration`.

**Image:** [hikashi1988/dctm_rrt](https://hub.docker.com/r/hikashi1988/dctm_rrt) (tag `noetic`)

```sh
docker pull hikashi1988/dctm_rrt:noetic
```

Or build it yourself from source (see [docker_related](docker_related)):

```sh
cd docker_related/docker
xhost +local:docker        # allow the container to connect to your X server
docker compose build
```

### Choosing the number of robots

Run the container with the `ROBOT_COUNT` environment variable set to **2, 3, 4, or 5** to select the fleet size:

```sh
ROBOT_COUNT=3 docker compose up
```

This maps internally to the matching launch-file pair (`duo`/`trio`/`quad`/`quin`) and runs both the Gazebo house world and the exploration stack for that fleet size, e.g. for `ROBOT_COUNT=3`:

```sh
roslaunch ros_multibot trio_house.launch
roslaunch dctmrrt_exploration trio_tb3_exploration.launch
```

As with the non-Docker run, exploration starts once you click a single point on the map in rviz using **Publish Point**. See [docker_related/README.md](docker_related/README.md) for GPU passthrough and startup-delay tuning.

## Paper

This repository is the reference implementation for:

> Lau, B. P. L., K. Pongsirijinda, Z. Cao, R. Liu, C. Yuen, and U.-X. Tan. 2026. “ **DCTM-RRT: Distributed and Communication-Aware Temporal Memory-Based RRT Exploration for Multi-AGV in Unknown Environments.**” Journal of Field Robotics 0: 1–24. https://doi.org/10.1002/rob.70408.

*(see [main.pdf](main.pdf) for the full paper)*

The paper documents the architecture (relative pose transformation, frontier partitioning, temporal-memory-weighted cost, stuck recovery), benchmarks DCTM-RRT against RRT and SMMR-Explore in simulation and against SMMR-Explore on real TurtleBot2 hardware, and reports the ablation study behind the goal-assigner and stuck-detection modules. If you use this code, please cite the paper.

## Constraints and limitations

These reflect the scope the paper's evaluation was conducted under, and the future work it identifies:

- **Localization drift**: Each AGV assumes knowledge of its own and its neighbors' initial poses and relies on local SLAM rather than a globally corrected one. Over extended missions, positional drift can accumulate without an integrated correction mechanism.
- **Communication assumptions**: Real-world testing used a partially compromised WiFi link at a single corridor location, not a sustained, complete communication failure. Behavior under total/persistent AGV disconnection has not been separately measured, though the design is intended to tolerate it by having each AGV fall back to the last known state of its neighbors.
- **Dynamic environments**: Frontier detection relies on each AGV's local occupancy map, which cannot distinguish temporary dynamic obstacles (people, moving vehicles) from permanent structure. This can cause frontier misclassification or repeated detection in dynamic scenes; specialized handling of dynamic obstacles is out of scope for the current implementation.
- **Fleet scale**: Testing covered fleets of up to 5 AGVs in both simulation and the real world. Communication overhead scales as O(n²) and per-iteration processing as O(n·|H|·F), so performance at larger scales (e.g. ~20 AGVs) has not been empirically validated; module update rates (50 Hz local RRT detector, 10 Hz global RRT detector, 20 Hz frontier filter, 5 Hz goal assigner) would likely need retuning for large fleets on lower-powered hardware (e.g. Raspberry Pi, Jetson Orin).
- **Statistical validation scope**: Core benchmark results (Sections 4 and 5 of the paper) are backed by significance testing; the parameter study, ablation study, and real-world experiments (5 runs per strategy) have not yet undergone the same statistical treatment.

See Section 6 ("Conclusion and Future Works") of [main.pdf](main.pdf) for the full discussion, including planned work on robustness under harsher communication/environmental conditions, deeper ablation of the frontier-partitioning and trajectory-cost components, and a distributed localization module to address drift.

## License

See individual package `package.xml`/`LICENSE` files. Original packages (`dctmrrt_exploration`, `relative_transform`, `BroadcastOdom`, `ros_multi_tb3`) are MIT licensed by Billy Lau. `map_merge` is BSD licensed by Jiri Horner.
