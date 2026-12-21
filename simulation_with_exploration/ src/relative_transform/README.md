# relative_transform

Computes the relative pose between two robots using only their locally-tracked odometry and their initial poses in a shared global frame — no merged map required.

## Why

In a communication-constrained multi-robot exploration setup, robots may not have access to each other's maps. If each robot knows its own initial pose in a common global frame (e.g. from a known starting layout) and tracks its own local odometry drift from there, the relative pose between any two robots can still be recovered.

## Functions

- `computeRelativePose(...)`: Given each robot's initial global pose and both its initial and current local odometry pose, returns robot2's pose relative to robot1 in the global frame.
- `computeRelativePoseLocalframe(...)`: Given the same initial poses plus robot2's current local pose, returns robot2's pose relative to robot1's local frame.

## Usage

```sh
roslaunch relative_transform relative_transform.launch
```

The `main()` entry point currently runs a small worked example with poses set at the origin, printing the computed relative pose — intended for manual verification of the transform math rather than as a standalone node for production use.
