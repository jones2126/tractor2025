# November 30 IMU-assisted heading readiness review

**Offline evidence review; assisted Auto remains held. No runtime changes.**

Window: 14:27:40–14:39:44 Eastern. All recorded pose statements use `LATEST_HEALTHY_NATIVE_GNSS_ANCHOR`. EKF is not used by this analysis.

## Natural heading losses

| Loss Eastern | Duration s | RTK healthy throughout | Recovery disagreement ° |
|---|---:|---|---:|
| 14:31:48.583 | 1.40 | True | 0.26 |
| 14:31:59.983 | 2.65 | False | 0.61 |
| 14:32:45.133 | 2.25 | False | 1.20 |
| 14:33:23.783 | 0.95 | False | 3.55 |
| 14:34:25.583 | 0.80 | False | 0.10 |
| 14:36:05.933 | 0.85 | False | 0.23 |
| 14:36:24.533 | 1.25 | True | 0.47 |
| 14:38:06.333 | unrecovered in window | False | not measurable |

Only two natural incidents retain healthy RTK position throughout, with healthy IMU and supported navigation throughout. The other incidents cannot demonstrate Phase 1 Auto permission because RTK position is also lost during at least part of the incident. Recovery disagreement is an endpoint comparison; heading accuracy during a genuine outage is unknown.

## Artificial heading outages with healthy GNSS retained as reference

| Mask | Windows | Endpoint median ° | Endpoint p95 ° | Endpoint max ° | Peak within window max ° |
|---|---:|---:|---:|---:|---:|
| 6 s | 542 | 0.43 | 2.15 | 12.35 | 12.35 |
| 10 s | 512 | 0.47 | 2.06 | 9.49 | 13.47 |

Windows begin about one second apart and overlap; their counts are not independent trials or a statistical confidence claim. They require healthy position AND heading throughout, so they exclude actual degraded intervals and do not establish performance under those conditions. Endpoint is the final native reference within 0.25 s before the requested horizon, never later than 6/10 s. Ten seconds is a diagnostic horizon; permission expires at 10 s. p95 uses nearest rank. Straight/stationary versus turn classification uses absolute gyro rate >3°/s for at least 25% of samples. It is a descriptive label, not a calibrated vehicle model.

Lower-speed subset (maximum reported GNSS speed <=0.6 m/s, allowing a tolerance around the planned 0.5 m/s) includes stationary data. The separate `moving_low_speed_masks` summary additionally requires median speed >=0.2 m/s and reports turn counts. Do not treat stationary-heavy statistics as a demonstrated low-speed turn result.

## Largest outlier: stale measurement applied as a new correction

At 14:33:25.933, reported correction age is 0.00996 s, yet the heading used by that correction was already about 0.190 s old when applied. The logged anchor is 238.22690° from the 14:33:25.733 observation. The next native heading is 245.70698° at 14:33:25.934. This is a fast turn near 0.7–0.8 m/s and roughly 38–40°/s, outside the intended 0.5 m/s test speed. Gyro integration over the extra 0.190 s is about 7.16°.

Current anchoring assigns that older heading to the later application time. Therefore age since correction and age of the correction’s GNSS measurement are different. A small correction age does not ensure a small initial heading discrepancy. This is supported by logged anchor events and source clocks, not a diagnosis based on satellite count.

Counterfactual source-time alignment assigns the same heading to its recorded GNSS decode time, then integrates IMU forward. It changes no sensor weights and adds no EKF. See `source_time_alignment_counterfactual` for endpoint comparisons. One window lacks the matching source sample and is excluded from that comparison. Native GNSS decode time is still not a hardware-synchronized measurement epoch; transport/receiver latency and IMU mounting effects remain unquantified.

## Method and verification

Prediction = frozen logged anchor heading minus change in calibrated relative counterclockwise gyro yaw. Use payload source monotonic clocks, not delayed recorder receipt clocks. Native references are deduplicated by heading timestamp. Match preceding IMU sample within 30 ms and require the same yaw segment. Natural recovery compares at the recovered heading’s decode time, avoiding a 20 Hz statement/measurement timing offset. Artificial masks intentionally freeze the anchor; all subsequent healthy GNSS remains reference only. The original live prediction is not mistaken for an outage prediction while GNSS keeps correcting it.

The reconstruction-versus-recorded-pose check is in summary.json. Reference disagreements are not surveyed true errors. No CTE, actual Auto stop, or steering performance claim follows from these heading comparisons. The related replay folder preserves the archive receipt and all seven verified segment manifests.

## Recommended next decision

Keep assisted Auto held while correcting/reviewing source-time anchoring and distinguishing measurement age from correction-application age. Then replay the change on this same evidence and agree heading/CTE acceptance limits. Prepare a staged blades-off 0.5 m/s Auto test with RTK Fixed required: healthy heading baseline, short mask, then verify actual Pause at the 10-second limit. This document does not implement or authorize that change or release.

## Moving low-speed subset

Median reported speed >=0.2 m/s, maximum <=0.6 m/s throughout. This is a descriptive subset, not a strict 0.5 m/s commanded trial.

| Mask | Windows | Turn windows | Endpoint median ° | Endpoint p95 ° | Endpoint max ° |
|---|---:|---:|---:|---:|---:|
| 6 s | 74 | 24 | 0.57 | 2.03 | 3.93 |
| 10 s | 74 | 19 | 0.67 | 1.55 | 2.06 |

## Counterfactual source-time alignment, all speeds

| Mask | Comparable windows | Endpoint median ° | Endpoint p95 ° | Endpoint max ° |
|---|---:|---:|---:|---:|
| 6 s | 541 | 0.42 | 2.15 | 6.15 |
| 10 s | 511 | 0.47 | 2.06 | 5.36 |

Reconstruction agrees with recorded live pose to numerical precision for at least 95% of snapshots; the maximum difference is about 1.06°. The largest differences are retained in summary.json. Treat reconstruction near anchor/update boundaries as approximate, not a bit-for-bit replay of all interleaved service events. This is another reason to validate a runtime change with the actual estimator and its tests before release.
