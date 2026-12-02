# December 2 morning startup: findings and successful activation

Recorded December 2, 2026, from Al's live PuTTY output and operator reports.
All clock times below are Eastern unless marked UTC. Documentation only at this
checkpoint; no further runtime code or service changes are authorized by this note.

## Outcome

Assisted-position enable completed both initial and post-restart preflights:
- /home/al/field_logs/2026-12-02/preflight_122143_157327.txt
- /home/al/field_logs/2026-12-02/preflight_122214_304183.txt

Post-activation: assisted position ready=True; reviewed encoder calibration digest
7ae17b8b5373ac742d46826d571e2a83edf146c6dca3984213830b4d7f472b98;
shared allowance 5 s, cap 0.5 m/s; IMU calibrated=True, heading anchor age 0.149 s;
left/right 50/51 distinct encoder samples in the window; recorder error=None,
losses=0; RTK Fixed, healthy fixed heading, actual Pause, JRK neutral2836.
Recorder session cfc83d263ecb4623bc1070e0e5640783, current segment at this checkpoint
/home/al/field_logs/2026-12-02/telemetry_171610_879678Z.
Earlier recorder session 7d69ae3cfd384834821858a96e3b5005 also appeared this morning:
collect the WHOLE day, not only the latest session/segment.

The enable tool reports latest-native heading anchors, EKF OFF and temporary
boot-only supported-pose settings. This is successful stationary activation,
not evidence of a completed AUTO mission or validated degraded-position control.

## Why startup was not smooth

### 1. A transient serial owner prevented the automatic USB recovery

The cold-start helper found left serial5879620 at /dev/ttyACM4 owned by PID530,
process name stty, throughout eight ownership checks spaced2s apart.
It reported SKIPPED_PORT_OWNED_OR_CHECK_FAILED. It correctly did not reset a
device owned by another process, but the producer then started with the left
encoder silent. There is no ongoing encoder-reset loop after startup.

Later ps showed PID530 had exited. An operator-approved producer restart then:
verified the port unowned, read zero bytes, applied targeted authorized=0,
waited2s, restored authorized=1, and captured41 advancing samples.
Result LEFT_RECOVERED. This establishes why this attempt skipped and why the
later attempt succeeded. It does not identify the launcher of stty or prove
an encoder firmware loss. No firmware upload was required.
The root cause of cold-boot USB silence remains unisolated.

### 2. Restarting the producer requires fresh IMU calibration

Calibration is held in producer memory and was lost on restart. A boot token
prevents blindly assuming engine-off again on later service starts; explicit
engine-off preflight confirmation arms calibration. Raw IMU samples alone
mean acquisition is alive, not that bias calibration has completed.
The dashboard remaining open was not identified as a blocker.

### 3. The stationary encoder threshold was too narrow for today's readings

IMU phase was waiting_stationary, calibrated=False. Confirmation was recorded
17:10:20.064431 UTC, with no calibration_failed event in the inspected selection.
Al confirmed tractor stationary. Snapshot showed fresh actual PAUSE, steering
PWM0, JRK targets2836/2836, GPS maximum0.017m/s, valid fresh encoders.
But left increments included +14/-17 and right +24/-19/+22 ticks per100ms.
The original startup-only bound +/-8 ticks reset stationary/calibration progress.

Al requested a range adjustment. Commit d02af34 changed ONLY the startup quiet
allowance to +/-32 ticks per100ms, interval-scaled; retained freshness/validity,
Pause, neutral, stationary GPS, settling, gyro/acceleration and sample-count checks.
Raw encoder ticks, reviewed scales, odometry and assisted-motion policy unchanged.
64 targeted tests passed. Al pulled/restarted and supplied canonical preflight PASS
with calibrated IMU and both wheels healthy.

This is observed stationary variation, not a complete noise model or permission
to loosen other limits. The earlier suggestion that it was merely the fixed
16-second wait was incomplete: the tick gate was a definite observed blocker.
The fixed wait remains brittle because stillness interruptions can restart the
3s stillness + 1s settling + 10s sampling sequence; it was not independently
established as the cause of this particular failure.

### 4. Mission activation had never completed

Dashboard Start Mission rejected 'Fresh confirmed supported pose required to start'.
navigation.json did not exist; systemctl Environment was empty. Producer running
and GNSS healthy did not mean the opt-in assisted package was enabled.
Initial activation had aborted on encoder/IMU readiness, before writing settings.
Missing navigation.json was therefore consistent with shadow-only operation,
not evidence that healthy GNSS was absent.

After the quiet-bound fix, full enable was still required. It deliberately runs
initial preflight, installs boot-only settings, restarts producer/bridge, restores
phone, then runs follow-up preflight and recalibration. Both passed at12:21/12:22.
Repeated raw PASS lines should not be confused with unrequested motion or a new
mission start; the two explicitly named preflight reports are the activation gates.

## Process learnings and pending improvements — NO changes made here

- Capture and identify the transient stty launcher from boot/service/udev evidence;
  do not blindly kill arbitrary serial owners or force resets of owned ports.
- Decide whether startup should wait longer or arrange ordering around that owner.
  The present check stops retrying after its bounded pre-start ownership wait.
- Replace generic dashboard pose errors with explicit not-enabled / missing /
  stale / unsupported / unconfirmed reasons, and show calibration progress/blocker.
- Report which stationary predicate is failing and its measured value.
- Consider bounded readiness polling instead of a fixed16s calibration sleep.
- Preserve the distinction between base startup PASS, assisted-package activation
  PASS, controller READY, operator AUTO, and actual bridge output.
- Assistant provided an invalid one-line diagnostic (extra parenthesis), then
  corrected it. Validate pasted diagnostic syntax before asking Al to run it.
- Treat wheel-jitter data as evidence; do not assume a formerly chosen limit
  covers every stationary field session. No more threshold changes proposed here.

## Next operator action and collection

Stationary assisted activation now passes. Engine on, blades OFF; dashboard/voice;
Manual to start; stop/PAUSE; mechanically disengage transmission; Start Mission;
PASS/READY FOR GUARDED AUTO; engage transmission while PAUSE; then handheld AUTO.
Do not operate the mechanical release while moving. Keep dashboard PuTTY open.

At completion: park, blades OFF, motor OFF, handheld PAUSE; mark times/engine hours;
leave about20s stationary capture; Ctrl+C dashboard and wait for prompt.
Collect using the existing module's creation date with today's explicit date:

```bash
cd /home/al/tractor2025 && history -a && sudo python3 -m tractor_rpi.tools.collect_field_day_20261201 --date 2026-12-02 --parked-engine-off-pause
```

Collector stops phone/acquisition/recorder. No further driving. It gathers all daily
segments across sessions/boots plus pursuit, dashboard, preflight, power, markers,
phone log families and service evidence. Read its warnings/missing-file reports:
collector success is not proof that a log never produced by a component exists.
Copy archive AND sidecar off Pi and independently verify before shutdown.
Do not append files to sealed recorder segments or discard Pi originals.
