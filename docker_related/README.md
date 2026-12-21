# Docker simulation environment

Runs the DCTM_RRT multi-robot exploration simulation (Gazebo + the `dctmrrt_exploration` package) in a ROS Noetic container, with the robot count selectable at run time.

## Layout

- `docker/Dockerfile` — ROS Noetic base image with Gazebo, navigation, gmapping, teb_local_planner and the catkin workspace built from `src/`.
- `docker/docker-compose.yml` — build/run configuration with X11 passthrough for Gazebo/rviz.
- `docker/entrypoint.sh` — maps `ROBOT_COUNT` to the matching `*_house.launch` / `*_tb3_exploration.launch` pair and runs both.
- `src/` — a copy of `../simulation_with_exploration/src/` used as the Docker build context. Keep this in sync with that directory before rebuilding the image.
- `gazebo_models/` — the 3 Gazebo models (`cardboard_box`, `grey_wall`, `table_marble`) used by the house world files, pre-seeded into the image's `~/.gazebo/models` so Gazebo doesn't need network access to the online model database on first run.

## Build

```sh
cd docker_related/docker
xhost +local:docker   # allow the container to connect to your X server
docker compose build
```

## Run

Set `ROBOT_COUNT` to 2, 3, 4, or 5 to select how many robots to simulate (defaults to 2):

```sh
ROBOT_COUNT=3 docker compose up
```

This runs, inside the container:

```sh
roslaunch ros_multibot trio_house.launch
roslaunch dctmrrt_exploration trio_tb3_exploration.launch
```

(substituting `duo`/`quad`/`quin` for `ROBOT_COUNT=2/4/5`).

Once Gazebo and rviz have both come up, the frontier detectors are waiting for a starting point and exploration hasn't begun yet. In the rviz window, use the **Publish Point** toolbar button and click once anywhere on the map — all of the frontier detector nodes (for every robot) subscribe to that same `/clicked_point` topic and each only need a single point, so one click is enough to start exploration for the whole fleet.

## Notes

- Requires an X server reachable at `$DISPLAY` for Gazebo/rviz GUIs (tested on Linux hosts with X11). `xhost +local:docker` must be run on the host before `docker compose up`.
- No GPU passthrough is configured — Gazebo/rviz render via software (Mesa llvmpipe), which works but is slower than hardware-accelerated rendering. If you have an NVIDIA GPU and the NVIDIA Container Toolkit installed, you can add `runtime: nvidia` and the usual `NVIDIA_VISIBLE_DEVICES`/`NVIDIA_DRIVER_CAPABILITIES` environment variables to `docker-compose.yml`.
- `EXPLORATION_START_DELAY` (seconds, default `10`) controls how long the entrypoint waits after starting Gazebo before launching the exploration nodes, to give the robots' map topics time to come up.
