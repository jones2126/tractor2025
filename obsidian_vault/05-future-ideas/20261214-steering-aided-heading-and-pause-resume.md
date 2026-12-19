# Steering-aided heading prediction and PAUSE-to-AUTO resume

Recorded December 14, 2026. **Future proposal.** The next North run uses the
[current heading handoff policy](../../tractor_rpi/setup/NORTH_POST_MISSION_20261214.md).
Evaluate these ideas after reviewing the field data from that run.

## Use steering intent to predict the start of a turn

Assume position remains RTK Fixed, heading F9P is still degraded, and the
five-second IMU-only window has expired. The position-derived heading comes
from the travel direction between recent Fixed positions. Near the start of a
turn that bearing can still reflect the preceding straight segment. Predict
the change in orientation over the next short interval from the steering
intent, then compare that prediction with gyro rotation and the next
position-derived bearing.

For a low-speed kinematic bicycle model, use

$$
\omega = \frac{v\tan(\delta)}{L}
$$

Here, $v$ is signed longitudinal speed in metres per second, $\delta$ is the
effective front road-wheel angle in radians, and $L$ is the wheelbase in
metres. The predicted yaw rate $\omega$ is in radians per second. Integrate
it from a timestamped heading using a consistent turn sign. Calibrate
steering counts to road-wheel angle and estimate the lag between target and
feedback before using the target in the prediction. Use the target to
anticipate the turn and measured speed and steering feedback to constrain
the rotation estimate. When measured speed is near zero, the model predicts
near-zero actual yaw rate even if the steering command has changed.

**December 13 example.** At **15:34:08.785 EST** the steering target was
**712 counts**, measured feedback was **397 counts**, and reported ground
speed was **0.004 m/s**. The target gave advance notice of the turn. It could
seed a forecast for when the tractor started moving, before the GPS chord or
measured wheel angle changed much. That sample by itself gives no evidence
that the tractor had started to yaw. The counts are raw telemetry. Use the
following motion and gyro data to check when the forecast should begin.

In offline replay, compare the current position bearing, gyro-aligned bearing,
and steering-aided forecast at turn entry. Measure lead time, angular error
against healthy F9P heading, and false turns when a command changes while
stationary. Compare target-only prediction with prediction that includes
measured steering and a calibrated actuator delay. Log each input timestamp
and the heading source so later outages can be diagnosed.

## Retain the last trustworthy heading across a stationary Pause

When heading F9P is still degraded and position remains RTK Fixed, save the
last trusted heading from confirmed forward motion for possible PAUSE-to-AUTO
reacquisition. Keep its source, time, position, and motion direction. While
paused, use calibrated signed wheel travel, gyro rotation, and the Fixed
position history to check whether the tractor has stayed near that pose without
turning. Repositioning, an odometry or IMU gap, and loss of RTK Fixed should
invalidate or disqualify the saved heading. Define its maximum age and allowed
pose change from replay and field evidence before using it for control.

Use the retained orientation as a provisional input to the existing
distance, heading, and forward-reacquisition checks for the intended next
waypoint. RTK Fixed supplies position at standstill. The retained heading
supplies the orientation for that check. Once the tractor is moving forward
with enough fresh Fixed displacement and valid signed wheel travel, the
producer can calculate a new position-derived heading for Pure Pursuit.

The policy decision is whether a qualified retained heading should ever
authorize a short, operator-requested start while the heading F9P remains
degraded. Evaluate that separately from displaying resume guidance. Before
considering motion authority, exercise a stationary stop, a shifted or rotated
tractor, movement in reverse, intermittent Fixed position, and failure to
obtain a new heading after starting. Specify when to return to Pause and
preserve the normal E-stop, corridor, operator acknowledgement and reacquisition
checks.

## Evidence and model reference

- Reproduce the December 13 heading-window comparison with the
  [offline analysis script](../../field_testing/tools/analyze_lat_lon_heading_20261214.py)
  and the verified daily archive.
- The dated shareable recording is `tractor01_north_heading_slice_20261213.json`.
  Use its steering target, measured feedback, ground speed and yaw timestamps
  to reproduce the 15:34:08 example.
- A kinematic bicycle model that treats steering setpoint and actual angle as
  separate quantities is described in the CMU Robotics Institute thesis
  appendix. https://publications.ri.cmu.edu/storage/publications/2023/08/Mateo_Guaman_Castro_MSR_Thesis.pdf#page=57
