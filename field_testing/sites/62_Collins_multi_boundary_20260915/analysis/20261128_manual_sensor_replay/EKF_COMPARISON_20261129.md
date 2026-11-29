# Offline EKF heading comparison - November 29, 2026

## What changed and what did not

Healthy GNSS heading is the selected heading in the existing navigation contract.
The five-second correction concerns a separate gyro prediction maintained in parallel.
Improving its pre-outage initialization does not mean replacing healthy GNSS with an estimate.

Four strategies were replayed causally: five-second anchors; latest native healthy GNSS anchors;
a heading/rate/gyro-bias EKF; the same EKF with provisional wheel/steering constraints.
No hidden GNSS update was fed to any strategy inside an artificial outage.
Native gyro samples were used, rather than differentiating corrected headings.

## Natural Transition 1 recoveries

Errors below compare predictions immediately before applying the newly recovered GNSS observation.
The five-second strategy is reconstructed from replay start; its anchor phase need not equal
the previously exported production snapshot. Native sample timing also differs from the earlier
last-pose/next-pose table. Do not substitute these numbers for that historical table.

| Event | Recovered GNSS | Five-second replay error | Latest-anchor error | EKF gyro/GNSS error | EKF plus nominal models error |
|---|---:|---:|---:|---:|---:|
| 1 | 232.02 | 0.09 | 1.32 | 0.76 | 0.77 |
| 2 | 233.14 | 2.44 | 1.29 | 2.37 | 2.36 |
| 3 | 232.54 | 3.81 | 0.18 | 0.68 | 0.68 |
| 4 | 215.43 | 1.43 | 0.10 | 1.20 | 1.20 |

For Event 3, the EKF prediction was about 231.86 degrees before correction; the returned GNSS was 232.54 degrees.
Latest-anchor prediction was about 232.73 degrees. Neither method wins every event.

## Seven artificial 10-second outages

Eligible windows were selected from the prior reference-quality replay in Transition 1, Square 2 and Transition 2.
Square 1 was excluded from scoring. Settings were declared in code before the replay, not tuned to these outcomes.
They are provisional assumptions, not empirically calibrated uncertainty. Selection uses reference quality retrospectively,
so these summaries exclude degraded-reference windows and are not representative of every outage.

| Strategy | Median per-window maximum disagreement | Worst per-window maximum disagreement |
|---|---:|---:|
| five_second_anchor | 3.52 deg | 9.22 deg |
| latest_native_gnss_anchor | 2.56 deg | 6.26 deg |
| ekf_gyro_gnss | 2.30 deg | 7.25 deg |
| ekf_with_nominal_models | 2.27 deg | 7.23 deg |

The EKF reduced typical disagreement relative to the five-second replay. A latest-anchor predictor had the smallest
worst-case disagreement among these candidates. Nominal wheel/steering inputs made very little additional difference.
This supports a comparison field run, not selection of a winning control estimator.

## Provisional configuration

State: compass heading, clockwise yaw rate, residual clockwise gyro bias.
Gyro measures yaw rate plus residual bias. Healthy GNSS measures heading.
Wheel and steering models constrain yaw rate; assumed positive error correlation 0.5 is included when combining them.
This does not establish the true cross-covariance. Body-Z gyro projection and host timing remain uncorrected.
GNSS corrections use at least 1-degree sigma. Other candidate noise settings are recorded in the JSON report.
Published sigma values are model estimates, not validated prediction intervals.
Outlier gating rejects very large GNSS residuals; such rejections are counted and recorded.

## Field candidate

Opt-in TRACTOR_EKF_OBSERVATION=1 records both EKFs and the latest-anchor predictor inside the existing position producer.
No new service, serial-device owner, UDP port, logger or worker thread. Existing recorder pose IPC captures the added block.
The established navigation statement, Pure Pursuit source, safety supervisor, speed/time limits and Auto hold are unchanged.
Observation faults disable the candidate and report an event while leaving the established producer running.
The existing readiness query cadence is unchanged; stale steering data is omitted. Offline replay had full recorded
status, whereas the live candidate sees the existing slower readiness-status snapshots, so model-input timing differs.

Detailed outputs: ekf_comparison_report_20261129.json and ekf_mask_prediction_samples_20261129.json.
Replay: python -m tractor_rpi.tools.phase1_heading.compare_ekf_20261129 --run <verified-day-directory> --output <this-analysis-directory>
