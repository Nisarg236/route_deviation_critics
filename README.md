# route_deviation_critics

![MPPI with the route deviation critic on the TurtleBot3 sim, 5x speed](docs/demo.gif)

DWB and MPPI critics that keep trajectories near the global path.

There are two bands around the path:

- Inner band, ±`filter_dist`: cost is (d / filter_dist)².
- Outer band, ±`max_route_deviation`: cost rises as a barrier, 1 + (d - filter_dist) / (max_route_deviation - d).
- Beyond the outer band the trajectory is rejected.

Each pose is projected near the previous pose's progress along the path. A trajectory never snaps to a later part of a path that loops back. The score is the mean cost over the poses. Both critics share this core and differ only in the controller interface.

## DWB

```yaml
critics: [..., "RouteDeviation"]
RouteDeviation:
  class: "route_deviation_critics::RouteDeviationCritic"
  scale: 50.0
  filter_dist: 0.3
  max_route_deviation: 0.6
```

## MPPI

```yaml
critics: [..., "RouteDeviationCritic"]
RouteDeviationCritic:
  enabled: true
  cost_weight: 5.0
  cost_power: 1
  rejection_cost: 1000.0
  filter_dist: 0.3
  max_route_deviation: 0.6
```

Set the plugin name to `route_deviation_critics::MPPIRouteDeviationCritic`.

## Visualization

Both bands are published as a MarkerArray on `<controller>/<critic>/route_deviation`, e.g. `/FollowPath/primary_controller/RouteDeviation/route_deviation`. The inner band is green and the outer band is red. Disable it with `publish_markers: false`.

The DWB critic declares `filter_dist` and `max_route_deviation` with ranges and re-reads them every cycle. Change them live with `ros2 param set` or as sliders in `rqt_reconfigure` under `controller_server`. The MPPI critic picks up changes through its parameters handler.

Other parameters: `route_start_window` (1.0 m, path length searched for the robot) and `projection_margin` (0.3 m, path window around each pose).
