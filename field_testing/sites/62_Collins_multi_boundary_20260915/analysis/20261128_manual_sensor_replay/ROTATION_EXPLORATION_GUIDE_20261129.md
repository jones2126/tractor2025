# Rotation exploration CSV - November 29, 2026

File: transition1_rotation_exploration_132925_133007_20261129.csv

November 28, 13:29:25 through 13:30:07 Eastern, covering Transition 1 events 2-4.
839 rows at the recorded producer pose rate, approximately 20 Hz; 102 columns.
This is offline exploration. No control, calibration, firmware or service settings changed.

## Columns to start with

- time_eastern / time_utc / elapsed_s: row timestamps and elapsed source time.
- heading_event and event_*: the previous table columns, repeated throughout the applicable degraded event. These are retrospective event summaries, including recovery information known only later; do not use them as causal inputs.
- gnss_heading_deg / imu_prediction_deg / navigation_heading_deg: reported GNSS, continuously integrated and periodically corrected prediction, and producer-selected output.
- prediction_minus_gnss_deg: shortest signed circular difference; prediction minus GNSS.
- prediction_seconds_since_gnss_correction / imu_sample_age_ms: correction age versus age of latest contributing IMU sample.
- imu_yaw_rate_cw_dps / imu_rotation_cw_since_start_deg: clockwise-positive measured gyro rate and integrated rotation relative to the first CSV sample. Both remain estimates, not surveyed actual rotation.
- position_confirmed / heading_confirmed / navigation_supported and GNSS quality fields: preserve which references were accepted and which numeric headings may be held/degraded.
- gnss_heading_decode_utc / gnss_speed_decode_utc: host decode timestamps, not receiver measurement epochs. Repeated snapshots do not imply new native observations.
- gnss_speed_mps: recorded GNSS speed. It is not a signed forward/reverse indication.
- bridge_drive_percent / bridge_steer_normalized: bridge-selected command; steering positive left, negative right. Drive percent is not m/s.
- teensy_steer_normalized / steer_setpoint_pot: command reflected by Teensy telemetry and target potentiometer position.
- steer_feedback_pot: measured steering mechanism position, not surveyed tire angle. Commissioned right=191, center=525, left=885. Do not assume a linear tire-angle conversion.
- steer_error_pot / steer_feedback_rate_counts_s: target error and adjacent-row feedback change rate. Repeated status snapshots can yield stair-step derivatives; use native steering timestamps for lag analysis.
- steer_direction / steer_pwm / steer_left_pwm / steer_right_pwm: low-level H-bridge drive status. Motor drive stops once steering reaches its setpoint; yaw may continue with motor PWM zero.
- steer_cmd_age_ms / steer_telemetry_age_s / status_receipt_age_s / steer_teensy_device_ms / steer_sequence: preserve timing/freshness and distinct device clocks. Teensy milliseconds are not Pi monotonic time.
- encoder_l_* / encoder_r_*: separate left/right device clocks, sample ages, continuity, raw delta ticks, reported speed/distance, and offline conversions.
- raw_delta_ticks_repeated and reported_delta_m_repeated: latest sensor sample repeated at the 20 Hz output rate. DO NOT sum these repeated columns.
- new_ticks_in_receipt_interval / cumulative_ticks_since_start: each eligible contiguous encoder record counted once, as it becomes available to the join. Late arrivals are counted once when available. These retain receipt timing rather than synthesizing simultaneous wheel samples.
- offline_speed_from_reviewed_scale_mps: raw signed delta ticks divided by reviewed ticks/m and native device interval. It differs from reported_speed_mps, which uses firmware's provisional scale.
- cumulative_distance_reviewed_m: unique tick accumulation divided by the reviewed wheel scale. Wheel intervals may straddle the CSV start by about 100 ms; these are not precisely resampled boundary integrals.
- wheel_speed_mean_reviewed_mps: average of the latest left/right converted speeds, only when both are fresh/contiguous. Wheels are asynchronous; this is not a synchronized odometry solution.
- left_minus_right_distance_reviewed_m: accumulated left minus right travel. For confirmed forward-positive signs and rear wheels, divide by measured rear track width to estimate clockwise yaw in radians. Track width and wheel identity must be verified before using that model.

Reviewed scales used offline: left 11324.463159335863 ticks/m; right 11303.42226070444 ticks/m.
Runtime scale_calibrated flags are retained; these calculations do not commission runtime encoder fusion.

## Join method and checks

Every source row must have arrived at the recorder no later than the pose row.
Sensor source monotonic time must also be no later than the pose source time.
IMU and wheel sample ages are included; status uses recorder arrival plus original per-field telemetry ages.
No interpolation or look-ahead join. GNSS, status and encoder values are held between native updates, not independent 20 Hz measurements.
All four raw segment manifests verified before processing. Unique encoder increment totals checked against cumulative ticks. Raw evidence unchanged.
Builder: field_testing/tools/build_rotation_exploration_20261129.py

## Proposed exploratory comparisons

1. Command -> measured steering response: compare bridge command, Teensy setpoint, feedback and PWM; quantify lag and whether the mechanism reached target.
2. Measured steering plus speed -> expected yaw rate: bicycle-model magnitude is v*tan(tire_angle)/wheelbase. Requires a reviewed potentiometer-to-tire-angle mapping and wheelbase, plus explicit sign convention. No tire-angle measurement or trusted mapping is present in this CSV.
3. Differential rear-wheel travel -> independent yaw estimate: (left_distance-right_distance)/rear_track_width, if wheel signs/locations and track width are established. Asynchronous timing, slip and scale errors matter.
4. Compare both with integrated gyro and changes in fresh healthy GNSS heading on matched time intervals. Separate missing GNSS updates from held numeric values.

The steering actuator is not the yaw actuator directly: steering position combined with travel causes yaw. PWM indicates movement/holding effort, not turning radius by itself.
