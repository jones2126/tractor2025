# Left encoder startup check and bounded recovery — November 30, 2026

## December 1 ownership-wait revision

The installed hook was present but skipped twice with
`SKIPPED_PORT_OWNED_OR_CHECK_FAILED`; it did not actually perform USB recovery.
The previous Boolean check hid the owner/error. It also consumed its one-shot
marker before checking ownership. Who owned the port at those boots is unknown.

The revised helper waits up to eight ownership checks, separated by 2 s, before
the initial probe and after USB re-enumeration. `fuser` has a 2 s timeout; owner
PID/process-name lookup has a 1 s timeout. It logs each result in
`ownership_checks`, including return code, stdout/stderr and available process
names. No process arguments/authentication tokens are logged. An ownership
skip, missing device or failed initial probe releases the marker so a later
service start can check again. A completed probe or actual USB recovery still
consumes the once-per-boot opportunity. An error-returning ownership check never
permits reset. PID=0/stopped-state and exact left USB identity checks remain.

The revised marker is `/run/tractor-position/left-encoder-startup-checked-20261201`.
The version change permits one stationary check after this update even if the
old helper had already recorded a skip. Do not delete markers to create reset
loops. No background process, periodic reset, force-unbind or firmware upload.
The existing drop-in adds TimeoutStartSec=180 for both established Heading
startup and the bounded helper; the producer still runs as al. Copy the revised
drop-in when updating, then daemon-reload. A normal producer restart invokes
this hook automatically; no separate manual USB operation should be needed.

The December 1 normal left firmware is now uploaded and reported valid 10 Hz
ENC,L at 0x40 on its first discovery attempt. After a full power cycle, however,
left samples were absent again and the old startup hook skipped. This is a
separate USB-silence problem, not evidence that discovery retries failed.
Test this revised hook on the stopped tractor and then a cold boot; neither
automatic cold-boot success nor root cause is established yet.

The original description below is historical where marker/wait details differ.

Prepared/tested on Windows. Tractor01 installation and stationary validation
are pending. No Teensy firmware or encoder I2C configuration is changed.

## Why

November 30 preflight again showed position RTK Float, healthy Fixed GNSS
heading, fresh corrections, silent left encoder and uncalibrated IMU. Left
silence prevents the existing stationary-calibration gate. It does not explain
the independent Float position solution. The November 28 firmware already
discovers exactly one validated responder at 0x40 or 0x43 at MCU startup.

## Startup behavior

Install `20-left-encoder-startup.conf` into the existing producer's drop-in
directory. It adds one root-only ExecStartPre command; the producer remains
User=al. The established Heading configuration/readback hook remains intact.

1. Require producer MainPID=0 and inactive/failed/activating state.
2. Claim `/run/tractor-position/left-encoder-startup-checked-20261130` once per
   boot. RuntimeDirectoryPreserve=yes prevents repeated service restarts from
   repeating recovery; reboot clears the RAM marker.
3. Wait up to 10 seconds for USB serial 5879620, vendor/product 16c0:0483.
4. Verify its serial port has no owner, then probe exclusively for four seconds.
5. If any bytes arrive, do not reconnect USB. Healthy ENC rows are distinguished
   from error/banner/malformed output. ERR output remains a sensor fault.
6. Only for complete silence, recheck ownership/producer state and locate exactly
   one matching sysfs device by serial/vendor/product. Deauthorize that USB
   device for two seconds, then reauthorize it. Restore authorization even if
   interrupted, provided the device identity still matches.
7. Rediscover by serial (tty number may change), then probe four seconds again.
   Three advancing device clocks are required for the helper's recovered label.
8. Close the probe port before the producer starts acquisition. No other serial
   device or USB hub is reset. No firmware upload, reboot, program-button action
   or I2C setting write is performed.

Failure is reported in the producer journal as `LEFT ENCODER STARTUP: {...}`.
It does not suppress GPS acquisition. Full canonical preflight still judges
current left/right encoder health and IMU calibration; this helper never grants
readiness or motion. It is startup-only, not a runtime reconnection loop.

Expected status: `LEFT_REPORTING` or, after silence, `LEFT_RECOVERED`.
`LEFT_STILL_UNHEALTHY`/missing/ownership/error statuses require investigation.
The check is bounded to approximately 48 seconds including maximum subprocess
timeouts, plus existing Heading startup time. Typical successful check is four
seconds; silent recovery takes about ten seconds plus USB re-enumeration.

## Install and validate today

After any tractor relocation: park, engine OFF, blades OFF, handheld Pause.
No remote service action was performed by the development checkout.

```bash
cd /home/al/tractor2025 && git pull --ff-only origin main && sudo install -D -b -m 644 tractor_rpi/setup/20-left-encoder-startup.conf /etc/systemd/system/calc-publish-position.service.d/20-left-encoder-startup.conf && sudo systemctl daemon-reload && sudo systemctl restart calc-publish-position.service && sudo journalctl -b -u calc-publish-position.service -n 20 --no-pager -o cat
```

`install -b` preserves any prior copy as a backup (ignored by systemd because
its name does not end in .conf). This changes only the named drop-in. Existing
phone/bridge/recorder units are not reinstalled. The hook runs on this restart,
then skips repeat checks until the next boot. Confirm actual output before
claiming recovery. This USB operation is not proof of an MCU/power reset and
will not necessarily repair I2C errors or firmware faults.

Then retry the current test activation while still engine OFF/Pause:

```bash
cd /home/al/tractor2025 && sudo python3 -m tractor_rpi.tools.phase1_heading.field_test_20261125 enable --stationary-engine-off-pause --latest-heading-anchor
```

This still requires RTK Fixed position and complete preflight. The startup
repair is independent of the GNSS Float issue. No weakening of that requirement.

## Removal

After stopping the producer while stationary/engine OFF, remove only the
installed `20-left-encoder-startup.conf`, then daemon-reload. Preserve its backup
and diagnostic journal if investigating. Do not remove other drop-ins or the
calibration-started token. A later service start without the drop-in behaves as
before. Repeated manual recovery within one boot is not automated.

## Tests and references

141 relevant tests passed, including identity/ownership guards, healthy/ERR
no-reset behavior, bounded waits, once-per-boot behavior, authorization restore
on interruption, and all existing position/preflight/safety regressions.
Heading startup proof now inspects its own ExecStartPre entry, so success of the
new helper cannot mask a failed Heading configuration command.

- Linux USB authorization interface:
  https://www.kernel.org/doc/html/latest/usb/authorization.html
- systemd per-command privilege prefix and pre-start ordering:
  https://www.freedesktop.org/software/systemd/man/latest/systemd.service.html

No claim of hardware validation or a confirmed root cause is made here.
