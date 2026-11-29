# Expanded heading review - November 29, 2026

Heading prediction update age and GNSS anchor age are different quantities.
The table uses seconds since last GNSS correction. Prediction itself was refreshed by recent IMU samples.
Delta is absolute circular difference between last prediction before recovery and the recovered heading, separated by approximately 50 ms. It is not independently measured heading accuracy.

All selected heading-degradation events are included; no production policy or firmware was changed.

## Transition 1

| Event | Loss / recovery Eastern | Duration s | Last trusted GNSS | Prediction at loss | Since correction s | Prediction before recovery | Recovery GNSS | Absolute delta |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| 1 | 13:29:21.931 / 13:29:22.731 | 0.80 | 238.56 | 235.06 | 2.22 | 232.24 | 232.02 | 0.21 |
| 2 | 13:29:25.931 / 13:29:27.531 | 1.60 | 224.06 | 228.20 | 1.22 | 235.43 | 233.14 | 2.29 |
| 3 | 13:29:34.731 / 13:29:36.731 | 2.00 | 241.70 | 235.28 | 5.02 | 228.92 | 232.54 | 3.62 |
| 4 | 13:29:41.331 / 13:29:41.531 | 0.20 | 218.02 | 215.46 | 4.62 | 214.63 | 215.43 | 0.81 |

Latest contributing IMU sample ages at loss (ms): event 1: 7.64, event 2: 5.89, event 3: 6.26, event 4: 1.13.

## Square 1

| Event | Loss / recovery Eastern | Duration s | Last trusted GNSS | Prediction at loss | Since correction s | Prediction before recovery | Recovery GNSS | Absolute delta |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| 1 | 13:30:59.331 / 13:31:00.131 | 0.80 | 166.78 | 166.82 | 2.58 | 167.26 | 167.36 | 0.11 |
| 2 | 13:31:05.531 / 13:31:06.331 | 0.80 | 172.30 | 176.40 | 3.78 | 183.86 | 182.83 | 1.02 |
| 3 | 13:31:16.331 / 13:31:17.331 | 1.00 | 248.74 | 248.07 | 4.58 | 248.04 | 248.54 | 0.50 |
| 4 | 13:31:20.531 / 13:31:21.331 | 0.80 | 248.73 | 249.19 | 3.22 | 248.77 | 248.69 | 0.09 |

Latest contributing IMU sample ages at loss (ms): event 1: 2.70, event 2: 8.55, event 3: 4.15, event 4: 4.56.

## Event 3 second-by-second

Signed gap below is prediction minus reported GNSS; negative means prediction is counterclockwise of GNSS.
Degraded GNSS numbers are retained for diagnosis, not reference truth.

| Eastern time | GNSS | IMU prediction | Signed gap | Correction age s | Heading quality |
|---|---:|---:|---:|---:|---|
| 13:29:28.031 | 234.19 | 237.50 | +3.31 | 3.32 | healthy |
| 13:29:29.031 | 237.74 | 241.85 | +4.11 | 4.32 | healthy |
| 13:29:30.031 | 242.78 | 241.89 | -0.89 | 0.32 | healthy |
| 13:29:31.032 | 247.64 | 246.10 | -1.55 | 1.32 | healthy |
| 13:29:32.032 | 248.01 | 245.39 | -2.62 | 2.32 | healthy |
| 13:29:33.031 | 245.59 | 241.88 | -3.70 | 3.32 | healthy |
| 13:29:34.031 | 242.33 | 238.21 | -4.12 | 4.32 | healthy |
| 13:29:35.031 | 241.70 | 234.29 | -7.41 | 5.32 | degraded |
| 13:29:36.031 | 236.36 | 230.95 | -5.41 | 6.32 | degraded |

## Interpretation

Last correction before Event 3 was approximately 13:29:29.715 (event receipt 29.733), using 240.75686 degrees.
Differences accumulated before the explicit heading failure: at 30.031, 31.032, 32.032 and 33.031, gaps were -0.89, -1.55, -2.62 and -3.70 degrees.
At 34.131, fresh reported GNSS was 241.69898 while IMU predicted 237.74656: -3.95242 degrees.
GNSS numeric heading then held at 241.69898, while IMU prediction moved another -2.46337 degrees to 235.28319 at 34.731.
Thus the apparent -6.41579-degree gap at loss combines approximately -3.95 degrees already present at the last numeric GNSS update and -2.46 degrees of subsequent gyro-tracked rotation.
Position lost Fixed at 34.331. Heading quality remained accepted until 34.731; this prevented the next correction requiring both healthy position and heading.
The invalid report at 34.731 had zero baseline and invalid flags; the numeric heading retained its preceding value.
The fresh GNSS update at 34.129 is a host decode timestamp, not receiver measurement epoch; temporal alignment remains an unresolved source of error.
This explains the composition of the apparent gap. It does not isolate why the earlier approximately 4-degree discrepancy accumulated. Candidate causes include timing alignment, gyro bias/projection, mounting motion, and GNSS reference error; none is established.

The observed recovery deltas are encouraging for heading assistance. These short events do not establish steering performance or an approved acceptance bound.
Producer support flags and incident timer behavior are unchanged; position loss is a separate question from heading usefulness.

Reproduce: python field_testing/tools/analyze_heading_events_20261129.py
Full numeric results: heading_events_transition1_square1_20261129.csv; high-resolution Event 3 data: event3_high_resolution_20261129.csv.
