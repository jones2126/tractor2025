# Next field test: latest trusted GNSS heading plus IMU — prepared November 29, 2026

**Current agreed test. Manual, blades OFF. Run date is flexible.**
This supersedes the EKF-observation activation instructions for the next outing.
The November 29 EKF experiment is retained for reference, but EKF observation
and wheel/steering heading fusion are OFF for this test.

## What we are testing

Healthy GNSS remains the selected heading. While position is RTK Fixed and
GNSS heading meets the existing quality checks, each new native heading updates
the gyro fallback anchor (about 5 Hz). Repeated 20 Hz packets do not cause extra
corrections. Between native updates, gyro integration continues. During heading
degradation, the fallback continues from its most recent trusted anchor.

This is one small change from the previous five-second correction interval.
Existing position/heading health gates, calibration, 0.5 m/s / 10-second assisted
policy, independent leases, raw GNSS UDP feeds and recorder remain unchanged.
Assisted Auto is still held. This Manual run collects evidence; it is not a
moving Auto stop validation. Encoders and steering are still recorded for later
distance/position analysis, but do not contribute to heading for this test.

The source defaults to the previous five-second behavior. A temporary runtime
flag selects this test, and explicitly disables EKF observation. No firmware
upload, new service or additional logger is needed.

## 1. Back at Tractor01

Keep tractor stationary, engine OFF, blades OFF, handheld PAUSE. Let boot services
start. Connect the handheld through the GL router and PuTTY as usual. If the
Pixel abandons Wi-Fi without Internet, keep mobile data off as in the verified
local-control test. A control-ready notice is not a preflight PASS.

Inspect the working tree and pull; do not discard unexpected local changes:

```bash
cd /home/al/tractor2025 && git status --short && git pull --ff-only origin main && git log -1 --oneline
```

## 2. Enable the simple test and complete preflight

```bash
cd /home/al/tractor2025 && sudo python3 -m tractor_rpi.tools.phase1_heading.field_test_20261125 enable --stationary-engine-off-pause --latest-heading-anchor
```

The tool checks initial readiness, writes temporary RAM settings, restarts the
producer/bridge, restores the phone service and repeats canonical preflight.
Stay stationary with engine OFF throughout. Require PASS, including IMU
calibration, both encoders, GNSS and recording. The handheld may briefly
disconnect during service restarts. If something fails, preserve the output and
diagnose it before driving; do not repeatedly restart healthy services.

## 3. Verify the test is being recorded

```bash
cd /home/al/tractor2025 && python3 -c 'import json,time; from tractor_rpi.telemetry_ipc import request; r=request({"op":"window","channel":"pose","since":time.monotonic()-1}); assert r["records"],"No recent pose"; p=r["records"][-1]["payload"]; assert p.get("heading_prediction_mode")=="LATEST_HEALTHY_NATIVE_GNSS_ANCHOR","Wrong test mode"; assert "heading_observation" not in p,"EKF observation should be off"; print(json.dumps({"mode":p["heading_prediction_mode"],"gnss_correction_age_s":p["pose"]["heading_anchor_age_s"],"heading_deg":p["pose"]["heading_deg"],"quality":p["pose"]["quality"]},indent=2))'
```

Expect the named mode, fresh/calibrated IMU, healthy position/heading, both
encoders fresh/valid and correction age generally under 0.5 s. The continuous
recorder captures the mode, prediction, correction age and raw data. Keep the
IMU in its fixed mount. Leave approximately 30 seconds of stationary engine-off
baseline after readiness, and note the engine-start time.

## 4. Manual drive

1. Start the engine. Stay parked in Pause approximately 30 seconds to capture
   engine-running sensor behavior; then confirm the handheld is live.
2. Drive the familiar clockwise square in Manual, blades OFF. Target around
   0.5 m/s using measured speed; Manual remains percent control.
3. Stop for approximately 10 seconds as a clear separation marker.
4. Drive the counterclockwise square at a similar speed. Use normal straight
   sides and controlled turns. Additional hard turns are not required.
5. Return to parking, select Pause, turn the engine off and note the time.
6. Leave approximately 20 seconds of stationary data before sealing.

No commands during driving. No helper required. Keep healthy GNSS available:
we can withhold it from offline predictions afterward while retaining it as the
reference. Note approximate start/end times of each square; the stop marker and
telemetry will help refine them in replay.

## 5. Seal the recording

```bash
cd /home/al/tractor2025 && python3 -c 'import json; from tractor_rpi.telemetry_ipc import request; print(json.dumps(request({"op":"seal"}),indent=2))'
```

Retain the printed directory and your times. Recording continues. Collect all
closed segments covering preparation, drive and parking, with preflight/pilog
files; selecting only the last segment can omit the squares. Use the actual
run date and segment names when packaging. No need to decide those names now.

**Mandatory before shutdown:** follow the
[field shutdown evidence checklist](../../field_testing/FIELD_SHUTDOWN_EVIDENCE_CHECKLIST.md).
Copy BOTH `wifi_primary_control_*.jsonl` and `phone_flight_recorder_*.jsonl`
sessions overlapping the run from the installed phone log directory (default
`/home/al/field_logs`) into the daily `phone_logs/` folder. Include them with
operator notes in the archive and verify the off-Pi copy before shutdown.
Recorder sealing alone does not collect these logs.

## Review afterward

- Confirm correction ages follow native heading updates, then grow during
  genuine heading degradation.
- Compare IMU heading with healthy GNSS, including loss/recovery discontinuities.
- Replay 6- and 10-second outages on straight sections and turns, and compare
  with the previous five-second method using identical intervals.
- Compare CW/CCW behavior, engine-off/on stationary rates and encoder distance
  against RTK Fixed travel. Keep candidate accuracy separate from stop-policy
  validation; do not change scales or Auto permission from one summary metric.

## Finish / rollback

Runtime settings disappear on reboot. To remove them without reboot, only while
stationary, engine OFF, blades OFF and handheld Pause:

```bash
cd /home/al/tractor2025 && sudo python3 -m tractor_rpi.tools.phase1_heading.field_test_20261125 disable --stationary-engine-off-pause
```

This removes the named temporary drop-ins and repeats service/preflight checks.
It does not erase recordings or revert source. If conditions are unsuitable,
postpone; no time-sensitive activation has been scheduled.

## Verification

129 targeted desktop tests passed, covering latest-native anchoring without
duplicate refresh, existing quality gates, gyro integration, 10-second expiry,
EKF-off activation, unchanged raw GNSS packets and existing supervisor/lease
regressions. Tractor01 installation and field validation remain pending.
