# 62 Collins North PAUSE interventions · December 13, 2026

The 24 AUTO requests produced 13 intervals of actual AUTO output. The bridge
ended 12 of those intervals on a safety check. One ended when Al selected
PAUSE. The final automatic stop occurred at **15:35:12.278 Eastern**, at
**300.273 m** of route progress on **Ring C**, about 75.7 m into the second ring.
The bridge never granted AUTO again in this session.

## Handheld actions

The accepted phone log contains **26 guarded PAUSE selections** during this
session. Twelve acknowledged an automatic stop that had already happened. Ten
followed AUTO requests that never produced actual AUTO output. One initiated a
stop from actual AUTO, at 15:24:54.579 (14.153 m). Three were selections from
MANUAL. The 11th blocked AUTO request went directly to a MANUAL request instead
of a PAUSE selection. The bridge retained its latch until a subsequent PAUSE.
The CSV also includes MANUAL changes, two page-hide transitions to PAUSE, and
phone link freshness events. These are distinct from the guarded PAUSE presses.

The first position-related safety stop preceded the handheld PAUSE by **23.74 s**.
Across the 12 automatic AUTO stops, the bridge still showed a fresh phone link.
The RAW GNSS checks were the initiating evidence. The bridge reported the same
three failed flags at each stop: Pure Pursuit command freshness, controller
telemetry freshness, and GNSS freshness as seen through that controller feed.
The direct recorder continued receiving GNSS frames during these stops. The
controller wait reason and the direct GNSS sample window identify what changed
before the bridge dropped AUTO. No automatic AUTO stop reported a route corridor
fault. The phone did report link freshness expiry at 15:30:21.796, about 3.5 s
after the bridge had already stopped AUTO, and again in MANUAL at 15:39:17.182.

## Automatic AUTO stops

All times are Eastern (EST). Route progress is the controller's along-route
measurement. The trigger column is the first applicable controller wait reason
found around each bridge transition, corroborated with direct GNSS samples.
For the DGPS event at 15:27:52, heading validity also dropped in the same window.

| Bridge switched to PAUSE | Route progress | Section | First GNSS issue | Handheld PAUSE |
|---|---:|---|---|---|
| 15:25:22.366 | 16.585 m | Entrance | Position dropped to DGPS | 15:25:46.110 |
| 15:26:25.693 | 24.797 m | Ring B | Heading validity lost | 15:26:36.238 |
| 15:26:46.894 | 26.936 m | Ring B | Heading carrier lost Fixed | 15:26:56.808 |
| 15:27:32.692 | 32.361 m | Ring B | Heading carrier lost Fixed | 15:27:38.206 |
| 15:27:52.000 | 33.117 m | Ring B | Position dropped to DGPS | 15:27:58.006 |
| 15:29:04.495 | 65.168 m | Ring B | Heading accuracy exceeded 1° | 15:29:10.508 |
| 15:30:18.289 | 110.512 m | Ring B | Heading carrier went Float | 15:30:28.514 |
| 15:31:33.086 | 163.092 m | Ring B | Heading validity lost | 15:31:40.304 |
| 15:31:56.882 | 171.912 m | Ring B | Heading carrier lost Fixed | 15:32:00.641 |
| 15:32:35.889 | 196.486 m | Ring B | Heading carrier lost Fixed briefly | 15:32:53.438 |
| 15:33:50.281 | 239.773 m | Ring C | Heading carrier lost Fixed | 15:34:04.026 |
| 15:35:12.278 | 300.273 m | Ring C | Heading accuracy exceeded 1° | 15:35:15.969 |

The final event began with estimated heading accuracy of **2.351°** at
15:35:11.773. The carrier then went to `none`, later briefly reported Float,
and heading validity failed repeatedly. The controller did not complete its
five-second GNSS stability window before the last AUTO request ended in a
MANUAL request at 15:38:11.597. This identifies the inputs that blocked AUTO.
The logs do not establish the physical reason the dual-antenna heading degraded.

## Evidence and replay scope

- Archive SHA-256 `298eeb72addec0feda8747556d598c43c51a81f8b380fc2b6024818978897a9b`.
  All 98 entries in `DAILY_SHA256SUMS` were independently verified after extraction.
- The archive contains one North dashboard controller session, from 15:23:22.464
  to 15:53:49.140, covering the entrance, first ring, and part of the second ring.
  The second ring is part of that session. No second controller launch was
  recorded in the archive.
- Actual bridge-output time within the replay window was roughly **6m 35s AUTO**,
  **11m 44s PAUSE**, and **12m 07s MANUAL**. These are command modes rather than
  proof of motion. The bridge status stream had one gap over 250 ms (379 ms).
  That gap is excluded from the mode durations. Summary fields record its length.
- The replay map uses raw recorded GNSS and thins it to about 5 samples per second.
  The event table and CSV use the original timestamped phone, bridge, and
  controller records. An event's map point is the latest recorded GNSS point
  within 0.5 seconds. Map locations are estimates when position quality degraded.

Open `north_pause_replay_20261213.html` locally. Filter **Safety stop** or
**Handheld PAUSE**, then select a time to jump to that location. The full sequence
with coordinates, route progress, source fields, and related timestamps is in
`north_pause_timeline_20261213.csv`.
