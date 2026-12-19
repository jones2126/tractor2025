# December 15 North mission replay and degradation analysis

The bridge made one automatic stop at **14:43:09.941 EST**, at **51.60 m**
of route progress. It reported `Pose unavailable: missing/stale statement`.
Raw position remained RTK Fixed and the heading carrier stayed Fixed through
the stop. Two separate heading degradations during AUTO were carried by the
IMU without interrupting motion.

## Automatic stop near the house

| A · First recorded failure | B · First subsequent good evidence | C · Time between observations | D · Actual AUTO resumed |
|---|---|---:|---|
| 14:43:09.941, bridge reported missing or stale pose | 14:43:09.941, bridge status snapshot already showed all health flags true | Within the same status record. The underlying failed read's duration is unknown. | 14:43:26.259 |

The diagnostic snapshot and the latched stop reason can describe different
reads. The raw navigation records around the stop were consecutive and
supported at roughly 50 ms intervals. The records immediately bracketing the
stop were **14:43:09.928** and **14:43:09.979**. Pure Pursuit continued
logging GNSS heading and position around the stop. The last preceding route
cross-track error was **0.104 m**, and the bridge reported a fresh phone link.

All **40 GNSS snapshots** in the two-second window centered on the stop had
RTK Fixed position. The heading-valid flag was true and the heading carrier
was Fixed throughout that window. In the 14 snapshots within 0.35 s of the
stop, the heading baseline was **1.081–1.090 m** and reported heading
accuracy was **0.530–0.533°**. A satellite reflection near the house is
possible, but the logs provide no matching GNSS degradation at the pause.
The immediate fault to investigate is the bridge's read of the producer's
navigation statement. The capture contains no details about the rejected
read. It does not establish whether the file was absent, aged out, or failed
another validation check.

The handheld requested Pause at **14:43:20.255** and AUTO at **14:43:26.197**.
Actual AUTO resumed at **14:43:26.259**, **16.318 s** after the stop. The
bridge also recorded separate operator-requested AUTO exits at
**14:41:29.698** and **14:44:50.106**.

## Heading and position degradation

Intervals below use the producer's confirmed-heading and confirmed-position
flags. Durations are the time to the first confirmed sample, without adding
a controller stability wait. The recovery difference compares the preceding
IMU-only heading with the first confirmed F9P heading.

| Signal | Start EST | First recovery EST | Duration | Recorded outcome |
|---|---|---|---:|---|
| Heading | 14:42:00.578 | 14:42:01.378 | 0.800 s | F9P heading became invalid. Position stayed RTK Fixed. AUTO continued with IMU heading. Recovery difference **+0.10°**. |
| Heading | 14:43:35.229 | 14:43:36.428 | 1.200 s | Last native heading sample exceeded the producer's age limit. Position stayed RTK Fixed. AUTO continued with IMU heading. Recovery difference **+0.94°**. |
| Heading | 14:44:50.380 | 14:44:51.179 | 0.799 s | Heading carrier went Float shortly after the operator selected Pause. |
| Heading | 14:48:51.978 | 14:48:52.178 | 0.200 s | Brief heading loss during the manual return. |
| Heading | 14:48:54.178 | 14:48:54.379 | 0.201 s | Brief heading loss during the manual return. |
| Heading | 14:48:56.539 | — | At least 2 min 18.8 s | Heading remained degraded through the controller log cutoff. Position-derived heading was unavailable. |
| Position | 14:49:07.929 | 14:49:11.928 | 3.999 s | Position went RTK Float during the manual return and then recovered to RTK Fixed. Heading remained degraded. |

There were **zero `LAT_LON_DERIVED` selections**. The two heading losses in
AUTO were shorter than the five-second allowance. During the later manual
return, brief heading recoveries did not reset the incident timer. At
**14:48:56.978** the producer reached the five-second deadline and rejected the
position bearing for insufficient displacement over its measurement window.
That was a separate event from the earlier automatic pause.

## Replay and provenance

Open [20261215_North_field_replay.html](20261215_North_field_replay.html)
and search **AUTO STOP** to jump to the stop. The replay uses
`tractor-sensor-replay-template-20261214.html`, shows the archived planned
route and recorded GNSS track, and spans **14:40:40.837–14:51:15.342 EST**.
The controller was running through the manual return. The bridge recorded
**3 min 4.6 s** of actual AUTO in that window. Event labels join the recorded
bridge, handset and producer histories. The displayed source indicates the
recorded navigation state, and assisted-use overlays require supported pose
while the bridge is in AUTO.

The download `field_day_20261215_20261215T195128_786144Z.tgz` matched its
sidecar and all **79** daily input hashes were verified. The shared replay
builder verified the archived telemetry segment manifests and recorded
stream counts. The source commit was `19148943086f1fd60bdf091e57a9a345b786225c`.
The HTML embeds the source hashes. Drag panning, zoom, event jumps, and
playback were exercised in Chrome offline.
