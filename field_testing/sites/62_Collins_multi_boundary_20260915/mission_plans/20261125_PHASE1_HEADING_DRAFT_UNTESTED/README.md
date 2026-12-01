# Phase 1 heading observation mission — November 25, 2026

**November 30 update:** this original 30 m package remains held. Al selected the
full previously driven boundary for a separate supervised Auto test with a
**5-second** IMU allowance and **0.5 m/s cap during assistance**, source-time
alignment and EKF OFF. Use sibling
`20261130_IMU_BOUNDARY_AUTO_DRAFT_UNTESTED/README.md` for current instructions.
Ten-second descriptions below are historical; installed current code enforces 5 s.

**DRAFT - UNTESTED IN THE FIELD. Assisted Auto is held for accuracy review.**

Current next-test direction (November 29): use the simple
`--latest-heading-anchor` option, with EKF OFF, following
`obsidian_vault/02-testing/20261129-next-field-test-latest-gnss-imu.md`.
This supersedes the EKF-observation outing suggestion below. Both test options
are temporary and mutually exclusive; default producer behavior remains unchanged.

November 29 addition: an optional `--ekf-observation` flag on the existing
`enable` action records comparison candidates inside the producer. It does not
replace the existing navigation statement or release Auto. The next Manual-only
run, recording check and rollback are documented in
`obsidian_vault/02-testing/20261129-ekf-heading-offline-and-manual-observation.md`.
No helper or moving-laptop command is required; heading outages can be masked
offline after the normal two-square capture.

Software implementation and replay have been executed; this package has not
been installed on Tractor01. No firmware change is required. Saturday is
November 28, 2026. Start with an observation-only Manual mission. The available
Auto candidate is the initial approximately 30 m of the previously driven outer
perimeter, at 0.5 m/s, with unchanged coordinates. Its launcher is deliberately
held because recorded heading disagreement reached 19.43 degrees. Do not edit
the gate to bypass this result. Field evidence and accuracy review must precede
any assisted-Auto release; no claim of commissioned navigation is made here.

## What is implemented

- One existing position service, with internal calculation module. No new daemon.
- Phase 1 requires current RTK Fixed position; no encoder position fallback.
- Healthy GNSS heading is used directly. Calibrated, continuous IMU heading
  supplies assistance when GNSS heading is unavailable/unacceptable.
- Assisted Auto output is 0.5 m/s (a stop stays zero), for **less than 10 seconds**
  from loss. At exactly 10 seconds, Pause latches. No distance budget.
- Five seconds of confirmed heading clears an unexpired producer incident;
  brief recoveries do not reset it. Supervisor latch still requires stopped,
  acknowledged handheld Pause. Existing local freshness, actuator faults,
  route/CTE checks and 500 ms command leases remain active.
- Raw GNSS feeds remain unchanged on 6002/6009/6010/6013. Atomic RAM pose is read
  independently by controller and supervisor; no contention or extra UDP port.
- Producer pose records include the navigation statement, source state and timing.
  IMU-reader failure leaves healthy GPS acquisition alive; no moving recalibration.

## Desktop verification and known limitation

November 28 field attempt stopped at initial preflight, before writing Phase 1
settings or restarting services. Output showed Heading serial I/O errors and
producer auto-restarts, left encoder silence, uncalibrated IMU, RTK Float and a
failed heading-satellite gate. The launcher previously printed an uncaught
`CalledProcessError` for this expected preflight failure. Corrected November 28:
it now exits cleanly, distinguishes unchanged/applied/removed test settings, and
does not automatically retry or relax any gate. Four new launcher regression
tests plus the existing 81 checks pass (85 total). Serial/device root cause is
not established; collect current journal/USB evidence before another activation.
Relocating the tractor during preflight does not satisfy stationary engine-off
calibration; park and follow the stationary procedure before the next attempt.

Additional November 28 diagnostic capture: the u-blox receiver repeatedly
disconnected/re-enumerated on USB 4-2, finally appearing as ttyACM7 (Heading
alias). At 11:21 the producer had run since 11:14:17, corrections were flowing,
and position/heading flags were mostly healthy; left encoder sample count still
remained zero. This establishes a USB disconnect episode, not its root cause.
The left encoder's absence blocks the required stationary calibration gate.
Also corrected the test-mask hook to run in `BootPositionApp.update_pose()`;
the inherited implementation alone was not reached by production. New tests
exercise both ingestion classes and mask expiry. Total targeted tests: 86.

81 targeted tests passed (heading prediction, timer boundary, expiry latch,
RTK loss, stale/missing/wrong-boot pose, IMU gaps, GNSS-only fallback, Manual,
E-stop, collector/controller input and existing safety regressions).
`replay_report.json` retains 58 complete 10-second masks from the November 19
manual capture. Median per-window maximum disagreement is about 1.1 degrees;
worst is **19.43 degrees**. This measures disagreement with recorded GNSS, not
surveyed heading accuracy. It does not isolate sensor mounting, GNSS error,
timing, or gyro scale as a root cause. No gyro scale was invented to fit it.

## Field preparation in PuTTY

All commands below start in the production checkout. Keep engine OFF, blades
OFF, tractor stationary and handheld in Pause for activation/restarts. First
review the README and any local changes; a failed pull must be resolved rather
than discarded. The pull changes files, not installed service settings.

```bash
cd /home/al/tractor2025 && git status --short && git pull --ff-only origin main && git log -1 --oneline
```

Verify the frozen candidate route/hash without starting anything:

```bash
cd /home/al/tractor2025 && python3 -m tractor_rpi.tools.phase1_heading.field_test_20261125 verify
```

Enable the observation contract for this boot only. This runs canonical
engine-off preflight, writes named `/run/systemd/system` drop-ins, restarts the
producer and bridge, explicitly restores phone control, then reruns canonical
preflight and calibration. The existing producer startup hook writes the Heading
profile to RAM and independently reads it back before acquisition. Require PASS.
It may take several minutes. An error does not grant readiness or motion.

```bash
cd /home/al/tractor2025 && sudo python3 -m tractor_rpi.tools.phase1_heading.field_test_20261125 enable --stationary-engine-off-pause
```

Check the candidate statement while still stopped:

```bash
cd /home/al/tractor2025 && python3 -c 'from tractor_rpi.position_model import read_navigation; import time,json; print(json.dumps(read_navigation(time.monotonic()),indent=2))'
```

Expect supported=true, position_confirmed=true, heading_confirmed=true before
testing. The regular boot recorder must be active. Do not start the old private
logger or another UDP 6009 consumer. Local-control-ready ntfy is not preflight PASS.
Phone/browser must remain on the GL router; keep immediate Pause/E-stop available.

## Observation-only Manual run

1. Inspect a clear short path and stopping space. Use the initial route section
   only if its current surroundings are clear; the package does not survey new
   obstacles or tractor swept clearance. Otherwise record a short clear manual
   straight and gentle turn. No blades. Do not run the Auto launcher.
2. Start engine only after stationary calibration and PASS. Select Manual and
   drive slowly; target approximately 0.5 m/s using the displayed measured speed.
   Manual remains operator percent control: the assisted **Auto** speed setting
   does not override Manual or establish an actual-speed regulator.
3. With healthy raw heading and straight travel, use a second PuTTY session for
   a 6-second software heading mask. Repeat once through a gentle turn if clear.
   The mask withholds heading only from estimation, not from GNSS recording.

```bash
cd /home/al/tractor2025 && python3 -m tractor_rpi.tools.phase1_heading.field_test_20261125 mask-heading --seconds 6
```

4. Pause for 10 seconds between maneuvers. While parked in Pause, a 12-second
   mask can check reported support expiry at 10 seconds. This is a **status**
   check, not proof that Auto motion stops; the software supervisor test covers
   command selection, and a later released field test must verify actual stopping.

```bash
cd /home/al/tractor2025 && python3 -m tractor_rpi.tools.phase1_heading.field_test_20261125 mask-heading --seconds 12
```

5. Stop, select Pause, park and turn engine off. Record engine times, maneuver
   times, masks, abnormal behavior and whether RTK/heading changed naturally.
   Stop immediately for unexpected steering, speed, link age or sensor faults.
6. Seal the recorder segment; capture continues in a new segment. Collect all
   closed segments spanning the run, their manifests/checksums, the dated pilog
   CSV, preflight reports and notes. Preserve originals. Existing export tool is
   `tractor_rpi/tools/export_telemetry_run.py`; do not export only the last segment.

```bash
cd /home/al/tractor2025 && python3 -c 'from tractor_rpi.telemetry_ipc import request; import json; print(json.dumps(request({"op":"seal"}),indent=2))'
```

## Rollback

Before field shutdown, also follow the repository's
`field_testing/FIELD_SHUTDOWN_EVIDENCE_CHECKLIST.md`: copy server command and
client flight-recorder phone logs into the daily `phone_logs/` folder, include
them in the export and verify the off-Pi copy. Telemetry sealing omits them.

Stopped, engine OFF, blades OFF, handheld Pause:

```bash
cd /home/al/tractor2025 && sudo python3 -m tractor_rpi.tools.phase1_heading.field_test_20261125 disable --stationary-engine-off-pause
```

This removes only this tool's `phase1-heading.conf` drop-ins and mask, restarts
canonical producer/bridge, restores phone service and runs preflight. Sensor
failure does not prevent removal of the test settings. Reboot also removes the
RAM drop-ins. It does not revert source files; default startup uses raw GNSS.

## Later assisted-Auto acceptance

Review replay outliers and new observation data, agree acceptable heading/CTE
error, then explicitly release a reviewed package. Before motion: cleared route,
full preflight, stopped Pause, controller ready, then operator Auto. The staged
controller command is in `field_test_20261125.py run`; it refuses while the hold
is present. First test confirmed GNSS; then a 6-second mask; finally verify a
12-second mask causes real Pause by 10 seconds. RTK loss must stop immediately.
No Phase 2 encoder assistance or mowing authorization is included.
