# Delayed heading correction: November 30, 2026

All times Eastern. Predicted IMU heading is the actual recorded service prediction, including its GNSS corrections, not a continuously frozen outage simulation. Clockwise turn rate is the bias-corrected IMU rate with its sign changed to compass convention.

| Time | GNSS ° | IMU prediction ° | CW rate °/s | Correction age s | GNSS age s | RTK Fixed |
|---|---:|---:|---:|---:|---:|---|
| 14:33:25.533 | 232.51 | 229.05 | 34.55 | 2.383 | 0.002 | No |
| 14:33:25.583 | 232.51 | 230.75 | 37.05 | 2.433 | 0.052 | No |
| 14:33:25.633 | 232.51 | 232.79 | 36.18 | 2.483 | 0.102 | No |
| 14:33:25.683 | 232.51 | 234.42 | 32.51 | 2.533 | 0.152 | No |
| 14:33:25.733 | 232.51 | 236.06 | 37.62 | 2.583 | 0.202 | No |
| 14:33:25.783 | 238.23 | 238.11 | 37.12 | 2.633 | 0.050 | No |
| 14:33:25.833 | 238.23 | 239.79 | 35.63 | 2.683 | 0.100 | No |
| 14:33:25.883 | 238.23 | 241.45 | 38.37 | 2.733 | 0.150 | No |
| 14:33:25.933 | 238.23 | 238.60 | 40.58 | 0.010 | 0.200 | Yes |
| 14:33:25.983 | 245.71 | 247.41 | 32.90 | 0.049 | 0.049 | Yes |
| 14:33:26.033 | 245.71 | 249.36 | 36.35 | 0.099 | 0.099 | Yes |
| 14:33:26.083 | 245.71 | 250.97 | 33.32 | 0.149 | 0.149 | Yes |
| 14:33:26.133 | 245.71 | 252.55 | 33.00 | 0.199 | 0.199 | Yes |
| 14:33:26.183 | 252.73 | 253.68 | 34.15 | 0.029 | 0.029 | Yes |
| 14:33:26.233 | 252.73 | 255.29 | 34.81 | 0.079 | 0.079 | Yes |
| 14:33:26.283 | 252.73 | 257.05 | 40.66 | 0.129 | 0.129 | Yes |
| 14:33:26.333 | 252.73 | 259.19 | 39.56 | 0.179 | 0.179 | Yes |

## Correction events

| Approx. application time | GNSS observation time | Heading ° | Age when applied s | IMU rotation over delay ° |
|---|---|---:|---:|---:|
| 14:33:25.923 | 14:33:25.733 | 238.23 | 0.190 | 7.16 |
| 14:33:25.934 | 14:33:25.934 | 245.71 | 0.000 | 0.00 |
| 14:33:26.154 | 14:33:26.154 | 252.73 | 0.000 | 0.00 |

Correction age measures time since the software applied an anchor. GNSS age measures time since the latest decoded heading observation. Neither is a hardware-synchronized satellite measurement epoch. The approximately 0.190-second delay runs from GNSS decode around 25.734 to correction application around 25.924, not recorder receipt time. The 7.16° figure is integrated IMU rotation over that delay.

Before 25.924, GNSS heading is healthy but RTK position is not healthy, which prevents normal re-anchoring. At position recovery the service can apply a heading that was decoded earlier. Inspect the next rows to see the correction age reset and resulting prediction changes. A prediction jump on re-anchoring is a software correction, not instantaneous physical rotation.

Source: original pose/IMU/anchor events from the verified November 30 capture. IMU joins use preceding source samples <=30 ms old. Event application UTC is approximate, derived from nearby producer monotonic/UTC pairs; receipt timestamps are stored separately in table.json.
