# Collision visualization

Active ego collision prediction uses the front-link/path-tangent method.
Rollout candidate and retained-path checks keep the paired-axle model. The
display geometry follows whichever model its detector actually checks.

Use a **MarkerArray** display on `/collision_detector/prediction_markers` with
RViz Fixed Frame `map`. The packaged `rviz/karcher.rviz` enables this display.

- `virtual_bumper`: thick green outline of the predicted bumper. If prediction
  is unavailable but pose is fresh, this shows **only the current padded vehicle
  footprint**, with a fault-reason label. No forward trajectory is invented.
- `first_collision`: green outline of the first colliding predicted footprint.
- `blocking_cell`: green outline of the occupied grid cell or object causing it.
- `collision_points`: a green sphere at the centre of the actual footprint /
  obstacle overlap region. Diameter defaults to 0.35 m. This marks the first
  blocking region, not every occupied cell or a measured LiDAR surface point.
- `prediction_fault`: the reason when a valid prediction cannot be produced.

The legacy Polygon display on `/virtual_bumper_rviz` still works; contact points
and fault text require the MarkerArray display. The packaged configuration uses
green for that Polygon and hides the auxiliary cyan footprint/path markers.

The display geometry uses a fixed height in **map coordinates**, default `z=0`:

```xml
<param name="visualization_z" value="0.0"/>
<param name="bumper_height_offset" value="0.0"/>
<param name="collision_point_size" value="0.35"/>
```

These are in `launch/collision.launch`; restart planning after changing them.
`visualization_z` shifts all collision display points; `bumper_height_offset`
adds an optional height adjustment just for the bumper. The fault text is 0.8 m
above the display plane so it remains readable. Height settings do not affect
the XY collision checks, occupancy map, stop thresholds or vehicle control.

**A red ego box is not always an obstacle collision.** Input/route faults also
request a stop and turn it red. When prediction is unavailable, old collision
markers are deleted and no collision point is shown. During clear-stop debounce,
the ego box may remain red briefly after the obstacle disappears; no old contact
point is retained then either. If pose is stale, the fallback outline and label
are also removed. Inspect `/collision_detector/safety_status` for the distinction.

The live snapshot motivating this update reported `healthy=false`,
`obstacle_stop=false`, reason `selected route invalid/unavailable`; it had no
computed collision point. The previous visualization deleted the entire bumper
in that case. Rebuild was offline; no nodes or private ROS masters were started.
