# November 30 manual sensor replay

Open replay_20261130_manual.html locally. All data is embedded; no server or internet needed.
Reuse lineage: November 19/28 sensor replay, existing shared drawing/geometry functions.

## Evidence and window

Downloaded archive SHA-256 and all seven sealed segment manifests independently verified.
Replay window: 14:18:30-14:41:00 Eastern; 144,720 full-rate IMU rows,
displayed in 100 ms bins with gyro/acceleration extrema and health-transition boundaries.
Raw originals remain in ignored runs/20261130_manual/2026-11-30.
Operator marks include engine start attempts, NoMachine difficulties, beginning the
backing/two-square run at 14:27:40, and motor off at 14:39:44. Marks are command-entry
timestamps; they do not establish exact maneuver boundaries. Later charger note at
15:00:51 is preserved in the source but outside replay. Motor hours noted as 104.6.

## Heading chart

White: reported F9P heading. Blue: once-anchored IMU heading. Orange: actual recorded
latest-healthy-native-GNSS-anchor prediction. Facts show correction age, mode,
phone-link freshness and bridge decision reason. Corrections must not be treated
as physical rotation. GNSS snapshots repeat native observations; heading is about 5 Hz.
Error chart orange is blank while producer heading-quality checks fail; blue uses
the logger's combined GNSS check. These are reference disagreements, not surveyed errors.

## Segment CSV

segments_20261130.csv contains 24 chronological inferred travel/stationary
intervals from 14:27:40 through 14:39:44. There are 1 strict 10-15 s
stop-marker candidates. Other stops >=3 s are retained, including near candidates
and parking. Motion intervals can contain short stops under the threshold.
Rows do not automatically assign clockwise/counterclockwise square identity.

Stop method: latest one-second median absolute firmware wheel speed <=0.03 m/s
for BOTH fresh, contiguous wheel streams, plus median reported GNSS speed <=0.05
m/s when its stream is fresh. Wheel freshness <=0.35 s; >=5 samples in the window.
Interruptions <=0.50 s are merged to tolerate stationary vibration/noise.
Interruptions up to 2 s are also merged only when GNSS median speed remains
<=0.05 m/s (maximum <=0.1) and net movement of each contiguous wheel stream is
<=0.03 m using the reviewed wheel scales. Longer stops are not forced into a
10-15 s classification; between-stop intervals may include creep/noise/short pauses.
This is an approximate stop/creep detector, with about half a second of smoothing
delay and 50-100 ms native timing. It does not prove zero ground motion or intent.
The firmware wheel scales are provisional; these stop labels do not recalibrate them.
Each row includes actual duration, strict/near marker flags, speed, RTK/heading
quality and overlap with an explicit control PAUSE.

## Mid-run PAUSE

At 14:32:03.630, bridge phone-link freshness was false. At 14:32:03.675, the
selected output and requested mode became PAUSE; reason was 'operator requested
Pause'. RTK position and heading were healthy at that transition. Manual resumed
at 14:32:10.160. The label means a Pause intent was received; it does NOT prove
that Al pressed the button. Al does not recall whether PAUSE was pressed.

Phone-server code can latch Pause on Manual heartbeat expiry, so the recorded
sequence is consistent with a brief communication problem followed by Pause.
The exact trigger remains unconfirmed without phone-server/flight-recorder logs,
which were not included in this bundle. Tractor01 was unreachable via SSH during
this home analysis. No RTK-triggered Manual safety stop appears in the capture.
There were 1327 Manual-output status snapshots
with RTK health false: Manual was allowed through GNSS degradation as designed.
Those are snapshots, not independent incidents or duration measurements.

Current supervisor code requires GNSS health for Auto, not Manual. Manual still
requires the phone link, actuator/controller health and command leases. No policy
or runtime code was changed by this replay analysis.

Other PAUSE entries are the initial parked state and final parking at 14:39:07.857.
pause_events_20261130.csv and pause_investigation_20261130.json preserve the distinctions.

## Remaining question

To isolate the mid-run trigger, collect the phone service's command/flight-recorder
logs spanning 14:32:03 next time Tractor01 is reachable. Default names are
wifi_primary_control_20261130*.jsonl and phone_flight_recorder_20261130*.jsonl under
/home/al/field_logs (installed --log-dir may differ). Look for
phone_freshness_expired, client lifecycle/visibility/reconnect events, and Pause
requests. Preserve these private raw logs outside Git; do not modify stop policy
from the generic bridge reason alone.
