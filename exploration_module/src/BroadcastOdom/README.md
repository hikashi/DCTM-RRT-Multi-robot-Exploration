# odom-broadcast

A small ROS package that republishes a robot's odometry position onto a shared topic as a `geometry_msgs/PointStamped`, so other nodes (e.g. a relative-pose or map-merge node) can consume a lightweight position feed without subscribing to each robot's full `nav_msgs/Odometry` topic directly.

The broadcast node only publishes when the robot has moved more than a configurable distance since the last broadcast, or when a maximum update interval has elapsed — whichever comes first.

## Node: `broadcast-odom.py`

Subscribes to a robot's odometry topic and publishes its position on a shared topic, tagged with the robot's name in the message header.

### Parameters

- `~rate` (float, default: `1.0`): Node loop rate in Hz.
- `~significant_distance` (float, default: `2.0`): Minimum distance (m) the robot must move before a new position is broadcast.
- `~robotName` (string, default: `robot2`): Name used to tag the published message (`header.frame_id`).
- `~odom_topic` (string, default: `/robot2/odom`): Topic to subscribe to for odometry.
- `~remap_topic` (string, default: `robot_position`): Topic to publish the shared position on.
- `~temporalUpdateRate` (float, default: `0.5`): Maximum time (s) between broadcasts, even if the robot hasn't moved `significant_distance`.

### Subscribed Topics

- `~odom_topic` ([nav_msgs/Odometry](http://docs.ros.org/api/nav_msgs/html/msg/Odometry.html))

### Published Topics

- `~remap_topic` ([geometry_msgs/PointStamped](http://docs.ros.org/api/geometry_msgs/html/msg/PointStamped.html))

## Usage

```sh
roslaunch odom-broadcast broadcast_odom.launch
```

See [launch/broadcast_odom.launch](launch/broadcast_odom.launch) for an example that launches one broadcaster per robot in a 3-robot setup.
