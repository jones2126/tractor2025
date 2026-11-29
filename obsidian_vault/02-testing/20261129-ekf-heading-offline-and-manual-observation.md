# Heading EKF comparison and next Manual observation — November 29, 2026

Status: **DRAFT — UNTESTED IN THE FIELD. Observation only.**
Al is home; no Tractor01 installation, restart or motion was performed here.

**Superseded for the next field outing:** Al agreed to the simpler latest-trusted-
GNSS-anchor/IMU approach after the nominal models showed negligible additional
benefit. Follow `20261129-next-field-test-latest-gnss-imu.md` instead. The EKF
instructions below are retained as an experiment record, not the next test plan.

## Clarification

When GNSS heading is healthy, the current navigation statement uses it directly.
The independent gyro prediction is corrected approximately every five seconds.
It can already disagree when heading degrades. Better pre-outage estimation means
improving that fallback's starting point, not distrusting healthy GNSS heading.

## Completed offline experiment

Verified the four November 28 raw segment manifests. Compared a reconstructed
five-second-anchor predictor, latest-native-GNSS-anchor predictor, gyro/GNSS EKF,
and EKF with nominal wheel/steering rate constraints. EKF state is heading, yaw
rate and residual gyro bias. No test-time hidden GNSS corrections were injected.

Seven eligible 10-second masks outside Square 1 gave median/worst per-window
maximum GNSS disagreements:

| Candidate | Median maximum | Worst maximum |
|---|---:|---:|
| Five-second-anchor replay | 3.52° | 9.22° |
| Latest healthy native GNSS anchor | 2.56° | 6.26° |
| Gyro/GNSS EKF | 2.30° | 7.25° |
| EKF with nominal wheel/steering inputs | 2.27° | 7.23° |

Event 3 recovery: GNSS 232.54°, EKF before correction 231.86° (0.68° difference),
latest-anchor prediction 232.73° (0.18° difference). These are native-IMU replay
samples, not the previous 20 Hz CSV samples. Reconstructed five-second anchor
phase can differ from the actual historical producer phase.

No candidate wins universally. Noise settings and correlation are predeclared
provisional assumptions; geometry is unverified. Reference eligibility was chosen
retrospectively, excluding degraded-reference masks. Reported filter sigma is
not a validated prediction interval. Keep Auto held.

Full results: Collins site `analysis/20261128_manual_sensor_replay/EKF_COMPARISON_20261129.md`.
Source papers and model assumptions remain in `ROTATION_FUSION_RESEARCH_20261129.md`.

## Implementation boundary

- `position_model.py`: `HeadingEKFObservation` and `HeadingObservationCandidates`
  are internal calculation classes, not new scripts/services.
- `calc_publish_position.py`: opt-in `TRACTOR_EKF_OBSERVATION=1` records
  `heading_observation` alongside existing pose/calibration IPC records.
- Records contain gyro/GNSS EKF, nominal-model EKF, latest-anchor prediction,
  correction ages, estimated residual bias, covariance-based sigma, update counts
  and provisional model inputs. Every candidate is `valid_for_control=False`.
- Default remains disabled. Existing navigation, raw GNSS UDP bytes, preflight,
  supervisor decisions, firmware, 0.5 m/s / 10-second policy and Auto hold remain.
- Sensor events are reused. Steering snapshots come from existing readiness
  queries; cadence is unchanged and stale steering inputs are omitted. This is
  slower than the offline full-status input. Raw status remains recorded for
  subsequent full-rate offline comparisons.
- Candidate exceptions disable only observation and emit a recorded diagnostic.
- 123 targeted desktop tests passed. Tests cover bias learning, compass wrapping, gaps, outlier rejection,
  correlated models, read-only snapshots, navigation/raw-GNSS isolation, boot
  ingestion, publication failures and temporary activation settings.

## Next field session — execute only when back at Tractor01

Stopped, engine OFF, blades OFF, handheld Pause. First inspect and pull GitHub:

```bash
cd /home/al/tractor2025 && git status --short && git pull --ff-only origin main && git log -1 --oneline
```

Enable the candidate using the existing stationary activation/preflight path:

```bash
cd /home/al/tractor2025 && sudo python3 -m tractor_rpi.tools.phase1_heading.field_test_20261125 enable --stationary-engine-off-pause --ekf-observation
```

This runs preflight before changing settings, writes temporary RAM drop-ins,
restarts the producer/bridge, restores phone service and repeats preflight.
Require PASS. Confirm actual recording of the candidate before engine start:

```bash
cd /home/al/tractor2025 && python3 -c 'import json,time; from tractor_rpi.telemetry_ipc import request; r=request({"op":"window","channel":"pose","since":time.monotonic()-1}); assert r["records"],"No recent pose"; p=r["records"][-1]["payload"].get("heading_observation"); assert p,"EKF observation absent"; print(json.dumps(p,indent=2))'
```

Expect `OBSERVATION_ONLY_NOT_CONTROL`, both EKF candidates available, gyro/GNSS
update counts advancing, and last GNSS correction age below about one second
while GNSS is healthy. A healthy encoder stream does not prove nominal geometry
is calibrated. Missing/stale steering observations may be omitted.

Drive the familiar two squares in Manual, blades OFF, approximately 0.5 m/s.
Include straight sections and gentle turns, with roughly 10-second pauses between
maneuvers. Note start/stop times and direction. No moving laptop operation or
helper is required; preserve healthy GNSS so outages can be masked offline.
Do not deliberately block the antennas or start the held Auto launcher.

Park, Pause, engine OFF, then seal as before:

```bash
cd /home/al/tractor2025 && python3 -c 'import json; from tractor_rpi.telemetry_ipc import request; print(json.dumps(request({"op":"seal"}),indent=2))'
```

Collect every closed segment spanning preparation, drive and stop, plus pilog
and preflight reports. The continuous recorder stays running. Review candidate
heading/bias, command-to-feedback lag, wheel/gyro disagreement and masked
prediction accuracy before proposing any control-source change.

## Rollback

The existing `disable --stationary-engine-off-pause` action removes the same RAM
drop-ins (including the observation flag), restarts the canonical services and
runs preflight. Reboot also clears these temporary settings. Neither action
reverts pulled source. Do not change or bypass the assisted-Auto hold.
