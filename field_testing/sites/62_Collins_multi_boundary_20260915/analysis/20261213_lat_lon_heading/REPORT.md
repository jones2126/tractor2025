# December 13 North mission position-derived heading

Analysis ran from first actual AUTO at **2026-12-13T15:24:24.999-05:00** through **2026-12-13T15:35:35.000-05:00**.
Inputs came from the verified daily capture `2026-12-13`, using the recorded GNSS and bridge status streams. Input files were checked against DAILY_SHA256SUMS.
The 20 Hz stream contained **13,357 snapshots** and **2,324 distinct-coordinate updates with RTK Fixed**.
There were **1,894** distinct Fixed moving AUTO updates, of which **1,864** had healthy F9P heading.

## Endpoint accuracy by trailing window

Errors are shown as **median absolute / 95th percentile absolute**. The endpoint reference scores the estimate at the time a controller could receive it. The straight and turn columns use actual AUTO samples with at most 10° or at least 20° of F9P heading change, respectively, over the preceding second.

| Window | All modes pairs | All modes error | AUTO pairs | AUTO error | Straight AUTO error (n) | Turning AUTO error (n) |
|---:|---:|---:|---:|---:|---:|---:|
| 0.4 s | 1,881 | 2.5° / 10.3° | 1,836 | 2.4° / 9.3° | 2.1° / 6.6° (1,433) | 6.1° / 15.2° (195) |
| 0.8 s | 1,890 | 2.4° / 17.1° | 1,824 | 2.4° / 13.2° | 1.8° / 6.0° (1,422) | 12.6° / 23.4° (195) |
| 1.2 s | 1,878 | 2.6° / 23.6° | 1,811 | 2.5° / 18.8° | 1.8° / 6.4° (1,411) | 18.0° / 32.7° (193) |
| 2.0 s | 1,832 | 3.2° / 35.7° | 1,765 | 3.1° / 28.2° | 2.2° / 8.8° (1,372) | 26.9° / 48.1° (189) |

## Time alignment and heading outage

The chord spans several fixes and represents past motion. The midpoint comparison below uses a past F9P reading near the middle of that same chord. End and midpoint columns use the same subset of AUTO estimates.

| Window | AUTO pairs | Endpoint error | Midpoint error | Unreferenced estimates, all modes | Estimates after final loss |
|---:|---:|---:|---:|---:|---:|
| 0.4 s | 1,835 | 2.4° / 9.3° | 2.1° / 6.3° | 64 | 7 |
| 0.8 s | 1,820 | 2.4° / 13.2° | 1.5° / 4.7° | 66 | 8 |
| 1.2 s | 1,811 | 2.5° / 18.8° | 1.3° / 4.3° | 68 | 8 |
| 2.0 s | 1,765 | 3.1° / 28.2° | 1.4° / 6.2° | 65 | 8 |

The last moving Fixed position update with a healthy heading reference in the window was **2026-12-13T15:35:11.685-05:00**.

The first failed heading measurement in the unrecovered loss was **2026-12-13T15:35:11.691-05:00**. There were **8** moving Fixed position updates after it. These include residual movement after the bridge switched to PAUSE.

## Method and limits

- Use one observation per changed coordinate, fresh recorded speed over 0.10 m/s, a chord at least 0.10 m long, and preceding position samples within 0.15 s of each target window. Reset position history after loss of RTK Fixed or a gap over 0.45 s between changed coordinates.
- Join by recorded timing and use only preceding heading measurements no more than 0.30 s old. Require valid Fixed heading, valid moving baseline of 0.80–1.30 m, and reported accuracy at or below 1°. The exact native GGA fix epoch is unavailable in this capture, so position times are first observation in the 20 Hz stream.
- AUTO rows use actual bridge output. All-mode rows do not exclude reversing. No body heading is inferred from reverse movement.
- The bearing describes how the position antenna moved. Steering in a tight curve and the antenna offset from the tractor reference point can separate that bearing from the measured orientation. Reported accuracy is agreement with the F9P reference.
- Estimates without a healthy heading reference demonstrate availability only. Overlapping windows are correlated. The offline analysis has no control authority.

## Source SHA-256 hashes

- `mission_152322_257664/pursuit.csv` · `b635f2e0bd8ac281d2626dc2ceea345dd96b591c374e727c0dd4d47c28e8a80a`
- `telemetry_193300_711438Z/gnss.jsonl` · `db06f60abb4f0cb5cd4e56b26886467ae082d701675dec34c8c32240d76f4cd6`
- `telemetry_193300_711438Z/status.jsonl` · `6f7627bb2d2573ec21ca49cbb427cab1781cee41e15b36f50bd9cacc0fac9b22`
- `telemetry_194800_717063Z/gnss.jsonl` · `290f68d42c41af0bef1bb7e575b37ac680e9c0b0a06e65a7d6e6f5874b28cbfc`
- `telemetry_194800_717063Z/status.jsonl` · `87db9cb2b0e6301845ddc30663d70c6a428b53cceee59e98f4d4015adbce02a4`
- `telemetry_194947_276818Z/gnss.jsonl` · `97a79d31f91162846961acec060b7ce10b0db9b5c4bb0b8aeca087dddb9ac51a`
- `telemetry_194947_276818Z/status.jsonl` · `99a5e4a83073b782fcf424642eccfa78e6e4508e0b0d7409ba3ca88b6e544e9b`
- `telemetry_200448_027862Z/gnss.jsonl` · `213b4488323aacb2503a9462f269941446dc6edb7b59fe63a4591a70fee50976`
- `telemetry_200448_027862Z/status.jsonl` · `603d1627d7fb61e752d9b41151efca5f2d4958b655d7632d5338f5a304162c31`
- `telemetry_201948_035999Z/gnss.jsonl` · `c3125dd115bf6738b90a7cec20512b7f3550250efd1d9d9c20aead1cbef68d3e`
- `telemetry_201948_035999Z/status.jsonl` · `223a4d4ffd8270a7f674a912bafc38df351454c063dfee6b2d9e50a8a72c40e6`
- `telemetry_203448_037372Z/gnss.jsonl` · `243873e50f35c03b9bedb2b14d944160d2b36960e11fed809e6ebde272328b76`
- `telemetry_203448_037372Z/status.jsonl` · `dbcb3692fadef6093b1c0ce7ded6bc15a0c717cee3896a3531b5c5cd0235b5a8`
- `telemetry_204948_069034Z/gnss.jsonl` · `68fcdc6e878b3f8568ad18b435be40b4564a6118697cf3bc9bc0a5afa12a8672`
- `telemetry_204948_069034Z/status.jsonl` · `243f47b744c9eeb0840f64fba5a903054f21bcd3c0f0d8f9e2282a3f22080400`
