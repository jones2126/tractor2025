# Assisted-position boundary test — December 1, 2026

**DRAFT — NOT FIELD VALIDATED. Prepared for Al's next supervised, blades-OFF field day.**

Same 3,462-waypoint / 689.949 m boundary as December 1; geometry, speeds and lookaheads unchanged.
This package adds encoder-assisted position to the already exercised IMU-heading path.
No firmware, new service, route widening or EKF is introduced.

## December 2 field arrival — first commands

Run one command at a time. Engine OFF, stationary, blades OFF, handheld PAUSE.
If a step fails, remain stopped and review the failure before continuing.
If the first command prints local edits, preserve/review them; do not reset or discard.

1. Synchronize:
```bash
cd /home/al/tractor2025 && git status --short && git pull --ff-only origin main
```
2. Verify the assisted-position package:
```bash
cd /home/al/tractor2025 && python3 -m tractor_rpi.tools.phase1_heading.field_test_20261125 verify --boundary-auto --position-assisted
```
3. Enable and require initial AND follow-up preflight PASS:
```bash
cd /home/al/tractor2025 && sudo python3 -m tractor_rpi.tools.phase1_heading.field_test_20261125 enable --boundary-auto --position-assisted --stationary-engine-off-pause
```
This restarts producer/bridge and restores phone control. Left USB recovery is conditional,
not an unconditional reset; a completed check/recovery earlier this boot is not repeated.
If encoder readiness fails, collect the startup result instead of repeatedly restarting:
```bash
sudo journalctl -b -u calc-publish-position.service --no-pager -o cat | grep -E 'LEFT ENCODER STARTUP|Encoder L'
```
4. Only after PASS, start engine (blades OFF), then start dashboard in a dedicated PuTTY:
```bash
cd /home/al/tractor2025 && python3 -m tractor_rpi.tools.phase1_heading.field_test_20261125 dashboard --boundary-auto --position-assisted
```
Open printed dashboard URL, click START VOICE GUIDANCE, refresh handheld; keep PuTTY open.
MANUAL to start → stop/PAUSE → disengage transmission → Start Mission →
PASS/READY FOR GUARDED AUTO → engage transmission while PAUSE → handheld AUTO.
Do not manipulate the mechanical release while moving.

At the end: park, motor OFF, blades OFF, handheld PAUSE; mark observations; leave about
20 seconds stationary capture; Ctrl+C dashboard and wait for its prompt. Then:
```bash
cd /home/al/tractor2025 && history -a && sudo python3 -m tractor_rpi.tools.collect_field_day_20261201 --date 2026-12-02 --parked-engine-off-pause
```
Keep 20261201 in the module name; --date selects today's folder. Collection disconnects
phone control and stops recording. No further driving. Download archive AND .sha256,
verify the downloaded hash, then shut down. No separate manual seal required with collector.

## Policy

- Healthy position/heading: direct GNSS, existing route speeds up to 1.0 m/s.
- Position degraded: last Fixed position plus signed mean wheel distance and best available heading.
  Scales: left **11324.463159335863 ticks/m**, right **11303.42226070444 ticks/m**,
  from the reviewed November 19 two-square fit. 16,384 ticks per sensor revolution remains unchanged.
- Heading degraded: existing calibrated, continuous gyro prediction. Healthy native GNSS
  heading can still correct that prediction while position is assisted.
- Either or both assisted: **shared 5-second time-only budget**, positive speed capped at
  **0.5 m/s**; zero/lower proposals preserved. Losing the second source does not restart the timer.
  A brief recovery does not reset it; both confirmed sources for five seconds clear the producer incident.
- At expiry or loss of required supporting sensor continuity/freshness: bridge latches PAUSE.
  Actual stopping includes scheduler/actuator response, not instantaneous deceleration.
  Stopped operator PAUSE acknowledgement then AUTO only after readiness and route reacquisition.
- Wheel errors, device resets/gaps, missing scales, stale IMU or stale common-wheel position
  cannot become trusted zero movement. Rebuilding position support after a gap requires a new
  Fixed position anchor. Wheel slip and GNSS antenna lever arm are not modelled.
- Estimates use the common wheel sample time, at most 250 ms old; no movement extrapolation.
  Raw GNSS UDP 6002/6009/6010/6013 is unchanged. navigation.json remains the opt-in control input.
  Manual does not gain a GNSS stop requirement. E-stop, leases, existing corridor check unchanged.

## Desktop evidence

129 targeted regression tests passed. A replay using the same production PoseModel, existing
scales and December 1 recording withheld position for 4.9 seconds in 34 candidate windows.
29 had eligible healthy reference/heading throughout; supported sample coverage was 100% in those.
Endpoint disagreement: **median 0.094 m, P95 0.222 m, maximum 0.235 m**.
Reference is recorded Fixed GNSS, not surveyed truth. Reconstructed GGA timing is approximate,
and this is not a field validation or a demonstrated real AUTO outage response.
See ../../analysis/20261201_assisted_position/REPORT.md.

## Field procedure — commands one at a time

1. Engine OFF, stopped, blades OFF, handheld PAUSE. Pull GitHub:

```bash
cd /home/al/tractor2025 && git status --short && git pull --ff-only origin main
```

If status shows local edits, preserve/review them before updating. The existing left-encoder
startup drop-in stays installed; no upload is required.

2. Verify package and reviewed calibration:

```bash
cd /home/al/tractor2025 && python3 -m tractor_rpi.tools.phase1_heading.field_test_20261125 verify --boundary-auto --position-assisted
```

3. Enable while engine OFF. This runs initial preflight, applies boot-only producer/bridge
settings, loads reviewed scales, restarts those two services and restores the phone service,
then requires follow-up preflight. Heading configuration/readback and left USB recovery remain
the existing startup hooks.

```bash
cd /home/al/tractor2025 && sudo python3 -m tractor_rpi.tools.phase1_heading.field_test_20261125 enable --boundary-auto --position-assisted --stationary-engine-off-pause
```

Require PASS including **Assisted position readiness**, both encoders and IMU calibration.
If calibration is still finishing, remain engine OFF and rerun canonical preflight; do not
repeat service restarts just to hurry calibration:

```bash
cd /home/al/tractor2025 && sudo python3 -m tractor_rpi.tractor_preflight --expected-firmware teensy_main_20261110_rpi_command_lease_v5 --confirm-engine-off --heading-wait-seconds 120
```

4. After PASS, start engine with blades OFF. In a dedicated PuTTY window, as al:

```bash
cd /home/al/tractor2025 && python3 -m tractor_rpi.tools.phase1_heading.field_test_20261125 dashboard --boundary-auto --position-assisted
```

Open the printed keyed URL, click **START VOICE GUIDANCE**, keep PuTTY open.
Refresh the separate handheld page to load its updated guidance.

5. Inspect route/obstacles, drive MANUAL to the established start. Stop, handheld PAUSE,
physically disengage transmission. Click **Start Mission**. This starts the proposal controller
after preflight without rearming engine-off calibration. It does not command AUTO.
Wait for **PASS / READY FOR GUARDED AUTO**. While still stopped in PAUSE, engage transmission;
then select handheld AUTO. Mechanical transmission release is not sensed by software.

6. Run the same boundary, supervised and blades OFF. Observe actual output/CTE and assistance
source/time. Do not deliberately disconnect GNSS or schedule live masks near obstacles.
If assistance expires, select PAUSE and wait for readiness. Repeated AUTO toggles do not restore
missing support. After Manual movement, route recovery may require repositioning.

Handheld guidance separates sensor waiting, stability checking, ready-to-resume and blocked
geometry. A resume-point distance/bearing and required facing heading, when unambiguous, is
advisory for Manual repositioning only; inspect the intervening path. Bearings are compass
degrees, not steering commands. Route recovery stays within the original next-2-m progress window.
Missing/stale controller data suppresses guidance; actuator/link errors take priority.
Messages/real browser layout and recovery behavior still require field verification.

7. Park, engine OFF, handheld PAUSE; mark observations. Close dashboard/controller with Ctrl+C
and follow field_testing/FIELD_SHUTDOWN_EVIDENCE_CHECKLIST.md to collect ALL daily segments,
pursuit/transcript/preflight/pilog/markers and both phone log families. Verify off-Pi copy before shutdown.
Do not run a second UDP 6009 logger.

## Rollback

Reboot clears the temporary supported-pose/position-assistance settings. To remove them now,
only while stopped, engine OFF and handheld PAUSE:

```bash
cd /home/al/tractor2025 && sudo python3 -m tractor_rpi.tools.phase1_heading.field_test_20261125 disable --boundary-auto --position-assisted --stationary-engine-off-pause
```

The older command without --position-assisted explicitly selects heading-only operation.
A package/runtime mismatch is rejected before controller launch.
