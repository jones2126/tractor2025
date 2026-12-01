# November 30 — boundary Auto heading and CTE test direction

Al's decision after reviewing the November 28/30 Manual runs:

- Primary success measure is cross-track error and actual AUTO steering.
- Use the previously driven boundary, including naturally degraded-heading areas.
- Best available IMU heading may support motion for **less than 5 seconds** from
  loss, with positive speed capped at **0.5 m/s** while assisted. No distance budget.
- RTK Fixed position is still required; encoder position assistance remains pending.
- The 14:38:06 loss was expected while entering covered parking, near wood roof
  and metal on an overcast day. Do not treat it as typical open-route degradation
  or assert a physical cause from that observation alone.

## Prepared implementation

`position_model.py`, internal to the existing position service, retains two
seconds of continuous gyro yaw and aligns an incoming correction to yaw at its
GNSS decode time. A delayed observation is advanced to the current orientation
instead of assigning its old heading to the correction-application time. GNSS
measurement age and correction age are recorded separately. This addresses the
0.190-second, 7.16-degree turn example; receiver epoch synchronization remains
unquantified. Assistance limit is 5 seconds in producer and bridge supervisor.
Both controller and bridge cap assistance speed without increasing a lower
proposal or converting zero into motion.

The existing Pure Pursuit log adds route-polyline CTE, heading source, incident
elapsed, correction age and measurement age. Legacy `cross_track_err_m` is the
lookahead lateral offset and stays distinct. Route CTE is based on an estimated
rear axle (heading-dependent antenna offset), not independently surveyed truth.
Existing corridor threshold remains; no new CTE stop threshold was chosen.

The full 3,462-waypoint route is copied byte-for-byte from the previously driven
boundary, approximately 690 m. Healthy navigation retains its 1.0 m/s maximum
and original lookaheads; only assistance is capped at 0.5 m/s. If all-speed
0.5 m/s testing is desired later, that is a different explicit test setting.

Use the existing tool with `--boundary-auto`. It selects a separate manifest,
matching bridge route hash, latest healthy native anchoring and EKF OFF. It
checks the new producer contract before launch. It does not use the frozen
launcher/private UDP logger. The old 30 m observation-package Auto hold remains.
No new service, UDP port, firmware, steering gain or route coordinate changes.

## Field checklist and evidence

See [the package checklist](../../field_testing/sites/62_Collins_multi_boundary_20260915/mission_plans/20261130_IMU_BOUNDARY_AUTO_DRAFT_UNTESTED/README.md).
Pull reviewed GitHub main in the field; stationary engine-off activation and
preflight precede positioning and controller start in Pause. Operator selects
Auto only after readiness. Natural heading losses are the initial test; no
helper or timed masks near obstacles. Collect dated pursuit log, raw/status/
pose telemetry, phone server and flight-recorder logs, pilog and notes. Compare
CTE median/P95/max, speed, steering feedback and recovery behavior by heading
source, with RTK valid. Distinguish proposed commands from actual selected output.

This is prepared desktop-tested code, not Tractor01 deployment or field
commissioning. Covered parking is outside the Auto test. No blade authority.
