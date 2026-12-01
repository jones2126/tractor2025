# IMU-assisted boundary Auto test — November 30, 2026

**DRAFT - UNTESTED IN THE FIELD. Supervised, blades OFF.**

Al selected the previously driven full boundary to measure actual Auto tracking
and steering through natural heading degradation. The manifest preserves all
3,462 original waypoints, headings, lookaheads and speeds: approximately 690 m,
same normalized SHA-256 as the November 4/11 mission. This is not the earlier
30 m observation package. No new obstacle-clearance or swept-envelope survey.

## Test policy and measurements

- Healthy heading: existing GNSS navigation and route speeds, maximum 1.0 m/s.
- Degraded heading: continuous, calibrated IMU prediction with source-time
  aligned latest healthy GNSS anchor; positive speed commands capped at 0.5 m/s.
  Lower commands stay lower and zero stays zero.
- At elapsed assistance **>=5 seconds**, select latched Pause. This is a time-only
  allowance from loss, not age since correction. A brief recovery does not restart
  the incident clock; five seconds of healthy heading clears an unexpired incident.
  Physical deceleration and actuator/lease response are recorded, not assumed instant.
- RTK Fixed position remains mandatory. No encoder-assisted position. A combined
  RTK/heading loss may stop Auto even if the heading allowance has not expired.
- Existing phone, serial leases, actuator protections and operator acknowledgements
  remain. Manual does not acquire a GNSS stop requirement.
- EKF OFF. Raw GNSS ports unchanged. No firmware or steering gains changed.

Primary outcome is route CTE during actual Auto motion: median, P95, maximum,
time above reviewed thresholds, and trajectories before/during/after assistance.
Also compare proposed steering, actual bridge-selected output, steering-pot
response, requested/measured speed, assist time and source recovery transitions.
Separate GNSS-only and assisted intervals, straights and turns, and RTK-valid
samples. Natural loss is the initial experiment; do not schedule artificial
masks near obstacles. Fewer natural events than expected is a valid result.

The added `route_cross_track_err_m` is rear-axle-to-active-route-polyline distance
from RTK position and the heading-based antenna offset. It is a tracking estimate,
not independently surveyed truth. The older `cross_track_err_m` remains the
lookahead target's lateral offset (`abs(yt)`), not this new metric. Its existing
2 m supervisor threshold is unchanged and is not an obstacle-clearance guarantee.
No new route-CTE stop threshold has been invented. Do not confuse these columns.

## Field steps — one command at a time

1. Engine OFF, stopped, blades OFF, handheld Pause. Pull reviewed GitHub `main`.
   Do not use the old November 4 launcher: it starts a competing UDP logger.
2. Verify the full boundary package without starting anything:

```bash
cd /home/al/tractor2025 && python3 -m tractor_rpi.tools.phase1_heading.field_test_20261125 verify --boundary-auto
```

3. After canonical stationary preflight passes, enable the revised package:

```bash
cd /home/al/tractor2025 && sudo python3 -m tractor_rpi.tools.phase1_heading.field_test_20261125 enable --boundary-auto --stationary-engine-off-pause
```

This first requires preflight, then restarts producer and bridge with temporary
same-boot settings and restores phone service. Producer startup performs the
existing Heading-F9P volatile RAM configuration and independent readback, then
left-encoder startup/readiness. Full preflight must PASS afterward. If calibration
is still settling, remain engine OFF and follow the reported failed check; do
not start the engine until IMU calibration/alignment and both encoders pass.
No new firmware upload is needed. Reboot removes the temporary test settings.

4. Inspect route/start/obstacles and ensure space for stopping. Start engine;
   use Manual to reach the known mission start, then return to Pause. Keep the
   handheld connected through the GL router. Confirm local steering control.
5. Start the controller while still in Pause (as `al`, not sudo):

```bash
cd /home/al/tractor2025 && python3 -m tractor_rpi.tools.phase1_heading.field_test_20261125 run --boundary-auto
```

The tool checks fresh supported confirmed heading, revised 5 s/source-alignment
contract, runtime route hash/settings, duplicate controller and full preflight
without rearming engine-off calibration. It requests the existing typed run
confirmation, starts proposal-only Pure Pursuit and writes a dated pursuit CSV.
Start the controller in Pause, wait for its ready/healthy feedback, then select
Auto on the handheld. Do not start motion merely because verification passed.

6. Observe actual CTE/steering. Pause immediately for unexpected steering, route
   departure, speed, obstacle approach or control-link trouble. Expect an Auto
   stop for RTK position loss or heading assistance lasting 5 s. After a safety
   latch, use the established stopped-Pause acknowledgement and controller
   reacquisition; never repeatedly switch to Auto to force progress.
7. At completion select Pause before Manual, park, engine OFF, `mark` observations,
   leave stationary capture, then close the controller. Seal/copy all recorder
   segments, pursuit CSV, preflight, pilog, operator notes and BOTH phone-log
   families. Follow `field_testing/FIELD_SHUTDOWN_EVIDENCE_CHECKLIST.md`; verify
   off-Pi archive before shutdown. No second UDP 6009 logger.

## Rollback

Desktop verification: **166 targeted tests passed** November 30, including
delayed heading correction, exact 5 s expiry/latching, speed cap/zero preservation,
route CTE geometry, package/runtime guards, controller recovery, bridge/phone
authority, leases and recorder/startup regression tests. This is not field
validation. Actual CTE, steering response and stopping behavior are the test.

Stopped, engine OFF, blades OFF, handheld Pause:

```bash
cd /home/al/tractor2025 && sudo python3 -m tractor_rpi.tools.phase1_heading.field_test_20261125 disable --boundary-auto --stationary-engine-off-pause
```

Removes this tool's temporary settings, restores default raw-GNSS control path
and reruns preflight. Does not erase recordings or revert installed source.

## Interpretation of November 30 parking loss

Al identifies the loss beginning 14:38:06 as entering covered parking with a
wood roof and nearby metal, under heavily overcast conditions. Degradation was
expected there. Preserve it as contextual parking evidence, not representative
open-route duration statistics. The observations do not isolate which physical
factor caused degradation. Do not drive Auto into that parking area as a test.
