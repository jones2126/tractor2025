# Operator-selected heading review - November 29, 2026

Intervals supplied by Al, Eastern time on November 28. Raw evidence unchanged.

The replay heading chart shows IMU heading anchored once per continuous segment.
The internal prediction is separately re-anchored while GNSS is healthy, approximately every five seconds.
Navigation uses GNSS heading directly when confirmed; prediction comparisons below are internal shadow heading versus that confirmed heading.

| Interval | Eastern | IMU rows | RTK Fixed | Prediction median / 95th / max disagreement |
|---|---|---:|---:|---|
| Transition 1 | 13:29:21 - 13:30:07 | 4929 | 85.0% | 1.30 / 4.29 / 6.24 deg |
| Square 1 | 13:30:15 - 13:32:44 | 15968 | 95.8% | 0.36 / 2.10 / 6.34 deg |
| Square 2 | 13:34:25 - 13:36:23 | 12646 | 95.6% | 0.61 / 3.23 / 8.25 deg |
| Transition 2 | 13:36:47 - 13:37:42 | 5894 | 100.0% | 0.76 / 2.09 / 3.34 deg |

All comparisons use shortest circular angle differences, handling north crossings.
GNSS turn totals are unwrapped reported headings, including degraded periods; they are descriptive, not surveyed truth.
No IMU timing-gap flags or yaw-segment resets occurred in these intervals.
Net turn agreement does not bound transient heading error.
First square net turn about 269 degrees CW; second about 264 degrees CCW. The supplied boundaries do not encompass 360 degrees of heading change. Do not revise operator boundaries without agreement.

The prior 52.82-degree result is a ten-second replay window beginning approximately 13:41:45 EST, outside all four driving intervals. It remains unresolved and is not evidence of a 52.82-degree driving error.
Complete ten-second sampled replay windows within these boundaries:
- Transition 1: 1 accepted windows, worst 6.36 degrees.
- Square 1: 6 accepted windows, worst 4.22 degrees.
- Square 2: 5 accepted windows, worst 4.99 degrees.
- Transition 2: 1 accepted windows, worst 1.59 degrees.

These sampled windows are not exhaustive, and validity gates reject degraded reference periods.
The once-anchored median disagreement grows from 1.89 degrees in Transition 1 to 6.30 degrees in Transition 2.
This is consistent with accumulated relative-heading drift, but does not isolate IMU bias, mounting, GNSS reference error or timing.
No control code, acceptance limit or encoder calibration is changed. Assisted Auto remains held.

Reproduce: python field_testing/tools/analyze_heading_intervals_20261129.py
