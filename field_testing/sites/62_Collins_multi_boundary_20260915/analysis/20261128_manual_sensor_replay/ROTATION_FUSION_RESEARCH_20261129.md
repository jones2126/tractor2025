# Rotation-source comparison and fusion research — November 29, 2026

This is an offline exploration of November 28, 13:29:25–13:30:07 Eastern.
No production estimator, calibration, service or policy has been changed.

## Updated CSVs

- `transition1_rotation_exploration_132925_133007_20261129_v2.csv`: all 839 original rows and 102 original columns preserved, plus 22 comparison/assumption columns. New fields are near the front.
- `rotation_comparison_1s_20261129.csv`: 41 selected rows with 23 principal columns, approximately one output per second. Its calculations use the same rolling windows as the detail file, not averages of angular headings.

`imu_heading_correction_age_s` is seconds since the last healthy-GNSS correction of the internal prediction. It reproduces the existing `prediction_seconds_since_gnss_correction` with a clearer heading. `imu_last_gnss_correction_eastern` is the corresponding correction time inferred from row UTC and monotonic correction age, accurate to host-record timing, not receiver measurement epoch. The latest IMU sample age is a separate field.

Every rotation comparison is clockwise-positive, in degrees, over the actual `comparison_window_s` interval. The predecessor is the latest available row at or before one second ago. Most windows span 1.00–1.05 s; one spans about 1.097 s because of a missing pose statement. Initial rows without a full window have blank comparisons.

## Four comparisons

### 1. GNSS heading change

Take the shortest circular difference between endpoint headings, accounting for north crossing. `gnss_rotation_healthy_window_cw_deg` is blank unless all recorded heading-quality states in the window are healthy. Raw endpoint differences remain in `gnss_rotation_raw_window_cw_deg` for diagnosis, even during invalid/held output. They are not truth during degradation. Position Fixed status is retained separately; GNSS heading quality and position quality are not the same gate.

The endpoints are the latest preceding decoded observations and may be held between roughly 5 Hz native heading updates. `gnss_heading_decode_span_s` shows their different time coverage. This is not interpolation to an exact receiver epoch.

### 2. IMU rotation

Subtract the continuous recorded gyro-integrated yaw at the window boundaries, reversing its sign to clockwise-positive. Do not subtract five-second-corrected prediction headings to obtain gyro rotation: GNSS corrections would appear as false physical turns. All contributing IMU states must be fresh/calibrated and in the same integration segment.

Body-Z gyro integration is the current recorded method. A tilted/moving sensor and chassis pitch/roll can make body-Z rate differ from rotation about local vertical. This is a candidate to investigate, not a diagnosed cause of the observed disagreement.

### 3. Steering position plus speed

The bicycle approximation is `yaw_rate_ccw = v * tan(delta) / L`, where `delta` is the equivalent front tire angle, `L` the wheelbase, and `v` signed forward speed at the rear-axle midpoint. Negate for clockwise-positive output. Integrate yaw rate across the comparison window; the CSV uses trapezoidal integration of available 20 Hz joined speed and feedback observations.

Use actual steering feedback rather than just the commanded target. The steering motor may be off once its setpoint is reached while the tractor continues turning.

**Exploratory assumptions only:** wheelbase 1.27 m and maximum steer 0.623 rad are defaults from `tractor_rpi/pure-pursuit/pure_pursuit_controller_20261022.py`. Convert pot feedback to a normalized value piecewise around right=191, center=525, left=885, then multiply by 0.623 rad. That reproduces a controller-style assumption; it is not a measured tire-angle map. Left and right geometry may require different nonlinear calibrations.

Speed is the mean of the two offline wheel speeds converted with the reviewed ticks/m values. Consequently this estimate shares encoder errors with the wheel-difference estimate. The GNSS antenna speed is retained but is not substituted for rear-axle speed; on a turn an offset antenna can have a different speed.

### 4. Left/right rear-wheel distance difference

For rear wheels rolling without appreciable slip, `rotation_cw_rad = (distance_L - distance_R) / rear_track_width`. This geometric relation does not require independently driven wheels; an Ackermann vehicle's rear wheels trace different arcs. It does require that the encoders measure the corresponding rear-wheel travel, with compatible forward-positive signs.

The exploratory track width is **0.7366 m (29 inches)** from the historical comment in `tractor_rpi/pure-pursuit/archive/pure_pursuit_grok_20251112.py`. It is unverified for this run. A separate chassis note titled `Brenham Tractor Dimensions.md` lists 28.5 inches; that discrepancy and chassis identity are unresolved. Neither is promoted to commissioning evidence. The assumed width is included in every output row.

Use the previously reviewed left 11324.463159335863 and right 11303.42226070444 ticks/m, without altering runtime scale flags. The CSV differences unique cumulative wheel distances from the previous join. These distances reflect asynchronous native wheel records as they become available, so boundary timing can introduce noise. Before fusion, re-integrate both wheels over matched native time intervals, account for device-to-host timing, and validate wheel signs/coupling.

The steering and wheel columns use `nominal` in their names and `model_geometry_status=HISTORICAL_ASSUMPTIONS_NOT_CALIBRATED`. Missing inputs remain blank; no unavailable estimate is replaced with zero.

## Practical research references

1. **Borenstein and Feng, 1996 — Gyrodometry: A New Method for Combining Data from Gyros and Odometry in Mobile Robots.**
   https://www.cs.cmu.edu/~./motionplanning/papers/sbp_papers/integrated2/borenstien_gyro.pdf
   Practical lesson: compare gyro and encoder rotation; their disagreement can flag short terrain/slip disturbances. Their proposed method uses odometry normally and substitutes gyro during substantial disagreement. It is a differential-drive experiment, not direct validation of Tractor01 or a justification for copying its thresholds.

2. **Fabrizi, Oriolo, Panzieri and Ulivi — Mobile Robot Localization via Fusion of Ultrasonic and Inertial Sensor Data.**
   https://www.cs.cmu.edu/~motionplanning/papers/sbp_papers/kalman/dead_kalman.pdf
   Practical lesson: explicitly estimate gyro bias and uncertainty. The authors compare two extended Kalman-filter structures; gyro-driven heading prediction with encoder-derived heading as a correction performed better in their slipping-wheel maneuver. Their absolute reference is sonar/map data; replacing that reference with healthy dual-antenna GNSS is our proposed adaptation, not a result demonstrated in that paper.

3. **Moore and Stouch, 2014 — A Generalized Extended Kalman Filter Implementation for the Robot Operating System.**
   Official project reference: https://github.com/cra-ros-pkg/robot_localization/blob/rolling-devel/doc/index.rst
   The project supports heterogeneous sensor inputs and selective fields. This is useful implementation context; no ROS dependency or extra production daemon is proposed. The paper's PDF was not fully retrievable through browsing in this session, so substantive method recommendations above rely on the two fully inspected papers.

## Proposed adaptation to Tractor01

Maintain one state such as position x/y, heading, speed and gyro bias inside the existing position service. Predict between updates using calibrated gyro and wheel travel. Use healthy dual-antenna heading and RTK position to correct the estimate, using wrapped heading residuals and their uncertainties. Add wheel yaw and steering geometry as constraints once their calibration and timing have been checked.

This is not four equal votes: a GNSS-anchored IMU heading already includes GNSS information, and both wheel-derived yaw and steering-plus-wheel-speed contain common encoder data. A filter should use the original measurements, an explicit process model and their covariance/dependence, or choose one correlated derivative as a check rather than counting it independently.

Determine residual/noise behavior using independent held-out healthy portions of the run, keeping GNSS reference unavailable during masked tests. Do not fit geometry and claim validation on the same segment. Reduce encoder influence when inconsistency suggests slip; increase uncertainty as anchors age. A disagreement test signals inconsistency, not proof of which source failed. The existing 10-second assistance limit and motion authorization remain separate from estimation.

## Suggested next investigations

1. Confirm rear encoder coupling/signs, rear track width, wheelbase, and a pot-to-effective-tire-angle curve.
2. Align source measurement intervals; compare all rotation increments on the same interval before tuning weights.
3. Look at Events 3/4 and straight sections to separate constant bias, steering response lag, geometry errors, and intermittent slip/timing effects.
4. Only then test an offline bias-estimating filter against held-out GNSS and deliberate outages.

## Verification and reproducibility

All 839 rows and all 102 original columns were checked for semantic preservation, including Eastern timezone strings. New correction ages equal the previous age column. Initial incomplete windows and degraded GNSS references remain blank. Comparison numbers were written through the bundled spreadsheet library, inspected, and a bounded preview reviewed. No XLSX workbook is required for these flat CSV outputs.

Analysis builder: `field_testing/tools/compare_rotation_sources_20261129.py`.
The original immutable telemetry manifests remain the input provenance in `transition1_rotation_exploration_provenance_20261129.json`.
