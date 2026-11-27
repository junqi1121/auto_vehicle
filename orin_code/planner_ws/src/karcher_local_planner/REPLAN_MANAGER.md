# Stable managed route and progress-triggered replanning

The tracker normally follows the original **global geometry**. With tracker
`path_source=1`, the manager owns a separate stable `/path_plan`. Normal mode
uses the full original global route; a replan installs one frozen bypass plus
a checked connector and the unchanged remaining global polyline. Subsequent
rollout previews never overwrite an executing route. The original global
publisher, topic and saved trajectory are unchanged.

## Startup and selection

Restart the existing planning launch:

```bash
bash ~/5_planning.bash
```

The default remains `path_source=0`: direct original-global tracking. To enable
managed replanning, use rqt_reconfigure on `/path_tracker/path_tracker_node` and
select `path_source=1`, or run:

```bash
rosrun dynamic_reconfigure dynparam set /path_tracker/path_tracker_node path_source 1
```

Selecting 0 restores direct global tracking and clears any managed bypass.
Rollout generation/perception continue for visualization in either selection.
The manager accepts/executes bypasses only when manager selection is active;
preview updates alone cannot change the tracker route or activate the cap.

## Routes, heartbeat and holds

| Topic | Meaning |
| --- | --- |
| `/path_tracker/planning/global_path` | Original global reference; never rewritten by the manager |
| `/path_plan` (`nav_msgs/Path`) | Latched full route; geometry changes only on global-route change, commitment or return to global |
| `/replan_manager/route_state` (`karcher_local_planner/RouteState`) | Fresh 5 Hz decision with route identity, hold and progress |
| `/replan_manager/committed_path` | Frozen bypass and connector up to its exact global join |
| `/replan_manager/chosen_path` | Diagnostic moving forward window; no longer the tracker's geometry source |
| `/path_tracker/planning/active_path` | Tracker's forward working window, used by collision detection |
| `/rollout_replanner/selected_path` | Continuously generated preview; not directly tracked |

`/path_plan.header.stamp` identifies one immutable geometry version; it is not
a heartbeat and does not expire by age. RouteState carries the same
`route_stamp`, a route ID, current publication stamp, phase, hold flag and arc
progress. The tracker requires fresh receipt/header age (default 0.75 s), a
matching route stamp and a false hold flag. Geometry and decision may arrive in
either order: unmatched data brakes until both agree. A latched old route does
not authorize motion after restart or an input failure.

During a hold, `/path_plan` stays unchanged while RouteState requests braking.
The compatibility `/chosen_path` is empty. When safe again, tracking resumes on
the same geometry; it does not adopt a newer rollout. Manager status exposes
`path_plan_id`, `committed_plan_id`, `replan_reason`, `hold_reason`,
`progress_paused` and alignment diagnostics.

## State transitions

| State | Behavior |
| --- | --- |
| 0 GLOBAL | Follow original global geometry; monitor forward global progress |
| 1 WAITING | Hold, request a post-trigger candidate and process arrivals in order |
| 2 REPLAN | Follow one frozen spliced route; validate its current forward window |

The trigger is **5 s without another 0.20 m of forward progress**. A commitment,
resume after an unavailable-input pause, or successful handback retains the
existing 2 s startup allowance where applicable: the initial committed-plan
window is 7 s; later stalls use the ordinary 5 s timer. Noise/backward movement
does not reset meaningful-forward-progress monitoring.

The manager requires mode 3, manager path selection, valid global geometry,
fresh localization and rollout-input readiness, and interaction state 0 or 1.
Interaction stop, manual mode, unavailable inputs and unknown validation faults
hold and pause timing. Global geometry has no age-based expiry; dynamic scene
inputs and new candidates still require freshness. Global-route geometry
changes reset progress and commitments. `monitor_in_manual` bypasses only the
mode condition for diagnostics; normal visualization/cap activity still requires
autonomous mode and actual manager selection.

Only a genuine valid-input no-progress timeout enters WAITING for a replacement.
Candidate arrivals must be generated and received after that trigger, remain
fresh and pass current validation. The bounded FIFO preserves oldest pending
arrivals; rejection proceeds to the next candidate. While following/holding a
commitment, later preview updates are ignored. A short geometry fault does not
immediately clear the route or request a different candidate.

## Splicing and global handback

A candidate must return to the same forward branch of the original global
route after its departure/maximum-offset section and minimum progress gate.
The manager retains the candidate's departure/avoidance section, creates a
sampled tangent-matched connector (`splice_join_length: 2.0` m along the global
reference by default), and appends the original global vertices after that join.
The caller checks the complete bypass/connector and 5 m of global continuation
against the current collision/global-bound validator before acceptance; the
preview-corridor check is optional and disabled by default.
A candidate without an appropriate return or a valid connector is skipped.

The global remainder is a reference, not a claim that all distant obstacles
have already been observed. While executing, current forward geometry is
revalidated; the tracker/collision detector use their own bounded forward window
of the same installed route. No unchecked straight shortcut is drawn across a
route discontinuity. Original global corners and continuation vertices are
preserved; the original global path object is not edited.

Handback requires progress reaching the frozen global join, distance within
**0.50 m** and heading within **45 degrees**, plus successful current validation
of the original global forward route. It does not depend on `/local_path` or
waiting for the end of the entire global continuation. The manager then
installs the original global route and resets its progress anchor to the known
forward global position. Forward geometry already matches, so this does not
jump to a newer local solution. `early_rejoin_enabled: false` disables early
phase handback; a reached final endpoint remains a fallback.

The global-centre deviation bound remains 3 m. The 4 m smoothed-reference
corridor remains a visual guide; `check_preview_corridor: false` disables its
rejection for candidate and committed-route validation. Vehicle geometry is 3.35 x 1.35 m before existing margins. Hard
turning-radius rejection stays disabled, while shape validity, current scene,
collision, global bounds and the original tracking-error limits remain.
See ROLLOUT_PREVIEW.md for generation limits and the optional radius check.

## Visualization, speed and diagnostics

Keep the existing Marker `/ego_box`: active replanning is green when collision
state allows motion; collision stop/fault red takes priority. No additional
vehicle box is published. The existing speed-limit node uses the latched
`/replan_manager/replan_active` heartbeat to add a **1.75 m/s** ceiling during
WAITING/REPLAN in autonomous manager execution. Collision and interaction zero
limits still win. Handback removes the replanning ceiling. Neither this node
nor its route messages publish actuator commands.

In RViz (Fixed Frame map), add Path `/path_plan` to see the stable full route.
`/chosen_path` and `/active_path` advance as windows; their changes do not mean
that the installed route was replaced. Existing MarkerArray
`/collision_detector/prediction_markers` includes the bright, opaque 0.12 m-wide
`virtual_bumper` outline. The old `/virtual_bumper_rviz` polygon remains for
compatibility and can be hidden if it duplicates the outline.

```bash
rostopic echo /replan_manager/status
rostopic echo /replan_manager/route_state
rostopic echo /path_tracker/path_status
```

Alignment diagnostics report distance/heading errors and remaining distance to
the global join. -1 indicates unavailable data for the current tick. The 5 Hz
manager timer adds up to one cycle of trigger granularity. The synchronous
validation RPC still has no cancellation; the independent tracker heartbeat
watchdog handles a missing decision. No ROS master or vehicle runtime is started
for verification; builds and offline geometry/message checks are stored under
`/home/paper/interaction/.runtime/stable-spliced-path-plan-update`.

The rollout validator now honors `collision_start_distance` (default 5 m) on
candidate, splice, committed-path and global-forward validation requests. The
skip is measured from the current front-link projection onto the submitted
path. Geometry/global-bound checks remain active on the skipped prefix; the
optional corridor check is disabled by default. Grid/box
obstacle checks and the standalone current-footprint obstacle veto are skipped.
The separate active collision detector continues its original complete checks.
