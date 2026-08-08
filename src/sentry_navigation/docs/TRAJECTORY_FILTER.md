# Navigation path smoothing and robust trajectory filtering

## Executed Nav2 path smoothing

Navigation uses a collision-checked Nav2 `SimpleSmoother` by default. Both the
single-goal and through-poses behavior trees run this pipeline after every
global replan:

1. NavFn computes the shortest feasible global path.
2. `SimpleSmoother` removes grid stair steps while retaining the planned path.
3. Nav2 checks the result against the global costmap and the published robot
   footprint.
4. Only the accepted smoothed path is passed to the MPPI controller.

Smoothing is limited to 0.15 seconds per replan. Dynamic obstacle avoidance
remains in MPPI and the 5 Hz local voxel costmap. Set
`use_path_smoothing:=false` to compare against Nav2's unsmoothed default path.

The separate robust filter described below remains an optional diagnostics and
preview tool; it is not used as the controller input.

The trajectory filter resamples and smooths a planned 2D route, limits the
change from the original route, and validates the result against an occupancy
map. It publishes a separate preview topic and has no robot-control side
effects.

## Processing and safety boundary

The implementation combines:

1. Equal arc-length resampling and a second-difference smoothness penalty.
2. A five-tap binomial convolution and Cauchy-like IRLS weights that reduce the
   influence of isolated waypoint contamination.
3. Fixed endpoints, a maximum displacement constraint, segment collision
   sampling, and blend-back toward the raw route when smoothing cuts a corner.
4. An O(n) pentadiagonal Cholesky solver and a configurable maximum point count
   and collision-sample budget to bound CPU and memory use on long routes or
   pathological parameter settings.
5. Optional circular-footprint checking. The default radius is zero for preview
   compatibility; set a radius when checking an uninflated occupancy map.

The robust weighting principle is informed by:

- <https://arxiv.org/abs/2404.00481>
- <https://arxiv.org/abs/2406.01380>
- <https://arxiv.org/abs/2210.02166>

This is not a reproduction of the papers' Convolutional UKF, Bayesian MHE, or
full dynamic-state models. It filters an already planned geometric path.

## Dynamic-obstacle responsibility

Dynamic avoidance remains in Nav2's established local-navigation stack:

- the local `VoxelLayer` consumes `/lidar/points` and updates at 5 Hz;
- the MPPI controller evaluates the current costmap with `CostCritic` and
  `ObstaclesCritic` using the configured 0.64 x 0.56 m footprint;
- the velocity smoother applies acceleration and timeout limits.

`/plan_filtered` is not connected to the controller. The filter currently uses
the static `/map` because a rolling local costmap is in `odom` while the global
plan is in `map`. Subscribing directly to that local costmap without a timestamped
TF transform would create a false safety claim. Nav2 remains authoritative for
live obstacle response.

## Offline filtering

```bash
cd ~/sentry_ws
/usr/bin/python3 src/sentry_navigation/scripts/filter_route.py \
  --route /path/to/route.json \
  --map /path/to/map.yaml \
  --output output/filtered_route.json
```

The output keeps `raw_route_xy`, writes the checked result to
`filtered_route_xy` and `route_xy`, and records configuration and metrics.

Use `--robot-radius 0.43` only for an uninflated occupancy map. Applying that
radius to a map already inflated for the robot would double-count clearance.

## ROS 2 preview

Build the package:

```bash
cd ~/sentry_ws
colcon build --packages-select sentry_navigation sentry_bringup sentry_description
source install/setup.bash
```

Enable the preview node during simulated navigation:

```bash
ros2 launch sentry_bringup bringup.launch.py \
  mode:=navigation platform:=sim simulator:=gazebo \
  use_trajectory_filter:=true use_rviz:=true
```

The node subscribes to `/plan` and `/map`, publishes `/plan_filtered`, and sends
state or rejection reasons to `/diagnostics`. It rejects stale paths, future
timestamps, frame mismatch, excessive route size, malformed maps, and paths for
which neither the smoothed candidate nor the raw route is collision-free.

The feature defaults to `use_trajectory_filter:=false`. Enabling it does not
change Nav2's controller input and does not publish `/cmd_vel`.

## Tests

```bash
cd ~/sentry_ws
PYTHONDONTWRITEBYTECODE=1 \
PYTHONPATH=src/sentry_navigation/scripts \
/usr/bin/python3 -m unittest discover -s src/sentry_navigation/test \
  -p 'test_trajectory_filter.py' -v
```

The command above runs the ROS-independent core suite. Run both core and ROS
message tests through the built package with:

```bash
source /opt/ros/humble/setup.bash
colcon test --packages-select sentry_navigation
colcon test-result --verbose
```
