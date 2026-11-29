# Transition 1 heading-degradation review - November 29, 2026

Operator interval: November 28, 13:29:21-13:30:07 Eastern.
This is a Manual observation run. No Pure Pursuit steering used the experimental pose.
Recorded navigation headings are output candidates; supported=false means they are not eligible for Phase 1 control.
All IMU samples remained fresh/calibrated in the four events. No wheel-based heading calculation is implemented.

| Event | Heading loss / recovery, Eastern | Duration | Last accepted GNSS | IMU at loss | IMU last before recovery | GNSS at recovery |
|---|---|---:|---:|---:|---:|---:|
| 1 | 13:29:21.931 / 13:29:22.731 | 0.800s | 238.56 | 235.06 | 232.24 | 232.02 |
| 2 | 13:29:25.931 / 13:29:27.531 | 1.600s | 224.06 | 228.20 | 235.43 | 233.14 |
| 3 | 13:29:34.731 / 13:29:36.731 | 2.000s | 241.70 | 235.28 | 228.92 | 232.54 |
| 4 | 13:29:41.331 / 13:29:41.531 | 0.200s | 218.02 | 215.46 | 214.63 | 215.43 |

Times are first recorded 20 Hz pose statements showing the changed condition, not exact hardware loss instants.
GNSS reasons are aligned to nearest recorded raw snapshots; a single snapshot contains multiple age/update sources.
Last-prediction/recovered-GNSS comparisons use successive records, approximately 50 ms apart; they are not independent accuracy measurements.
Raw heading may retain an old numeric value despite invalid flags. Do not interpret that as a trustworthy update.

## Findings

1. 13:29:21.931-22.731: carrier none, invalid heading/relative-position flags, reported baseline zero. Position not Fixed throughout. Assistance timer already about 17 s, inherited from approximately 13:29:04.932. Published prediction 235.06 to 232.24 degrees, but supported=false throughout.
2. 13:29:25.931-27.531: invalid flags/zero baseline during part, carrier Float during part. Position recovered at 27.331, but inherited assistance timer was already beyond 10 s. Unsupported throughout. Prediction 228.20 to 235.43 degrees.
3. 13:29:34.731-36.731: invalid flags/zero baseline during part, carrier Float during part. Timer had cleared after five seconds of healthy heading, so it started at zero here. Position not Fixed until 36.331: prediction unusable for first 1.6 s, supported for final 0.4 s while heading remained assisted. Prediction 235.28 to 228.92 degrees.
4. 13:29:41.331-41.531: reported heading accuracy 1.26887 degrees exceeded the 1-degree limit; baseline about 1.0804 m. Position remained Fixed, calibrated IMU fresh. Prediction 215.46 to 214.63 degrees was supported throughout. The previous incident clock had not cleared: elapsed already 6.60 s, not zero.

## Timer and correction meanings

The five-second anchor interval and ten-second assistance allowance are separate clocks. Anchor ages at losses were 2.22, 1.22, 5.02 and 4.62 s.
The incident timer clears only after five continuous seconds of healthy heading, not every brief recovery.
Healthy heading selects GNSS directly even if the incident timestamp remains; an already-latched safety supervisor would separately require the existing Pause acknowledgement.
Actual Auto stopping or supervisor latching was not established by this Manual recording.

## Questions supported by these data

- Did heading alone fail, or did position also lose Fixed? Three of four episodes included position loss; Phase 1 requires Fixed position.
- Was the predicted heading already offset at loss? Compare last trusted GNSS, the correction age and IMU prediction before evaluating drift during loss.
- How much did prediction change during the gap? Differentiate accumulated pre-loss offset from incremental gyro prediction.
- What discrepancy remains when healthy GNSS returns? Observed adjacent-record differences: 0.21, 2.29, 3.62 and 0.81 degrees; return GNSS is a comparator, not surveyed truth.
- Should brief recovery reset the budget? Existing policy requires five healthy seconds; this affects events 1, 2 and 4. No policy change is made here.
- How should recovery discrepancy be assessed before accepting correction? No new threshold or recovery blending is implemented in this review.

Reproduce: python field_testing/tools/analyze_transition1_heading_20261129.py
Source records and full per-statement navigation/raw GNSS snapshots are in transition1_heading_events_20261129.json.
