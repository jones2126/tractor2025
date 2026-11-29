# November 28 manual sensor replay

Open replay_20261128_manual.html locally; no network or tractor connection required.

Archive and all four closed segment manifests independently verified on Windows.
All consumed channel counts match closed metadata. Raw originals are preserved.
This replay includes 118,958 full-rate IMU rows, displayed in 100 ms bins
with gyro/acceleration extrema and extra health/segment transition boundaries.
Timeline starts 2026-11-28T18:24:00.000020+00:00.

GPS positions and IMU comparisons are recorded observations. Direct-serial position
decode age replaces the old standalone logger's UDP packet age in the displayed
health test. Position Fixed, heading validity/freshness/carrier/accuracy and baseline
checks follow the preceding replay; these labels do not reconstruct motion authority.
Detailed fractions and overlapping condition episodes are in summary.json.
Snapshot rates are not independent GNSS measurement rates (heading is about 5 Hz).

Wheel speeds and delta ticks use the latest preceding source record within 0.5 s;
no future samples are joined. Scale is provisional, not calibrated. Status is joined
the same way, using recorder arrival time where no source UTC exists. Drive chart
shows joined Manual-percent output, Pause zero, other/missing modes blank.
Steering is actual pot feedback. JRK VIN alone cannot determine engine state.

Heading comparison is the recorded once-anchored IMU output, not the separately
five-second-reanchored shadow pose and not a navigation estimate. The shadow pose
remains invalid for control. Timing gaps break integration; yaw across segments
cannot be subtracted. Host read intervals do not reconstruct missed sensor samples.

Operator notes: approximately 13:25 to 13:40 EST, two manual squares. Engine
was off before the 13:40:08 12-second heading-mask command. Actual navigation
support transitions are analyzed separately; the command time is not loss time.
Ten-second-stop events are automatic candidates, not confirmed maneuver boundaries.
Raw GNSS remains available during the software mask. The replay health bands
reflect recorded GNSS properties; they do not display estimator masking.

Full source SHA-256 provenance is embedded in the HTML and summary.json.
Derived artifacts are separate from raw recordings. Nothing here changes control.
