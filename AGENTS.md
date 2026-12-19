# Codex Context — Tractor Robot Project

## Active mission dashboard and North heading handoff

The active mission dashboard ran on Tractor01 on December 13. The
position-derived heading handoff is on GitHub `main` in commit `7baab40`.
On December 14, the Windows checkout was verified at the same commit with no
tracked differences from `origin/main`. Tractor01 ran the assisted North
configuration on December 15. Preflight passed after restoring the GPS device
links and moving out from cover. The short field run ended early because the
ground was too wet. The IMU carried two heading degradations during AUTO.
The run did not exercise the five-second handoff to position-derived heading.
See the [December 15 field analysis](field_testing/sites/62_Collins_multi_boundary_20260915/analysis/20261215_north_replay/REPORT.md).

Place reviewed route TXT files directly in `missions/active/` and push to
GitHub. North is the sole initial mission. The new workflow uses the committed
files from the last verified boot sync and starts the dashboard after the sync
attempt. Startup shows a failed sync so it can be corrected before Start Mission.
The dashboard writes `/run/tractor-mission-dashboard/dashboard-url.txt` and
sends the URL through ntfy. The URL carries the dashboard operator key.

From **Open Startup**, confirm parked, engine off, blades off and handheld Pause,
then select **Run Preflight**. Use the dashboard result from the current boot and
synced commit. Select and visually review the mission. **Start Mission** saves
the previewed bytes and commit into the daily log folder and starts Pure Pursuit
with that file. Enter AUTO through the handheld after readiness. **End Mission**
ends the controller run and sits immediately to the left of **Open Post Mission**
in the dashboard controls. The December 14 North configuration requires
IMU-assisted heading and reviewed wheel-encoder position assistance for
`20261211_backyard_mission_North_UNTESTED.txt`. Other active missions use
standard GNSS. North starts with confirmed GNSS heading and position and both
assistance sources ready. The December 14 installer enables a position-derived
heading handoff at five seconds of degraded F9P heading. It requires fresh
RTK Fixed positions, a nominal 0.4 s bearing window with at least 0.10 m
displacement, and signed calibrated wheel travel averaging at least 0.10 m/s
forward over that interval. The 0.5 m/s assisted speed cap remains in force.
If the bearing is unavailable at or after the deadline, AUTO stays in Pause
until F9P heading recovers and the normal resume checks pass. The five-second
encoder-assisted position limit remains in effect. See the
[December 14 setup](tractor_rpi/setup/NORTH_POST_MISSION_20261214.md).

The RPi supervisor joins current proposals for the dashboard-launched run.
Boot sync verifies the checked-out commit. The dashboard owns file preview and
the handoff to Pure Pursuit. The bridge no longer selects a configured route hash
under the active dashboard workflow. See the
[deployment and rollback procedure](tractor_rpi/setup/ACTIVE_MISSION_DASHBOARD_20261211.md).
Older dated launch instructions below document historical field runs. The old
field tool and boundary dashboard moved to `tractor_rpi/archive/phase1_heading/`.

### Stable USB device names on Tractor01

Use a verified hardware serial number for UDEV rules when it uniquely
identifies the device. For the two direct-connected F9Ps, use the USB
controller hardware address and physical port. On Tractor01, controller
`1f00300000.usb` port 1 is `/dev/gps-base-link` and port 2 is
`/dev/gps-heading`. Use the `ttyACM` nodes only as the resolved targets of
those names. Linux assigns USB bus numbers, USB device numbers, and
`ttyACM` numbers at enumeration. Keep those numbers out of role assignments.
The two F9Ps share a USB vendor and product ID. Verify the physical mapping
before changing a rule or moving a cable.

After the December 15 reboot, both F9Ps were visible on USB bus 3, while
the installed rules expected bus 4. The missing links blocked the position
service before GPS, IMU, and encoder sampling began. Commit `1914894`
installs the controller-and-port rules through
[`install_tractor01_gps_usb_20261215.sh`](tractor_rpi/setup/install_tractor01_gps_usb_20261215.sh).
On December 15 the installer verified both receiver links and the position
service reported active. Startup verifies the mapping before configuring
the heading F9P. Preflight reports a mapping failure before waiting for GPS
packets. See the [Tractor01 USB setup](tractor_rpi/setup/tractor01_rpi_setup.md).

## Current mission planning progress - December 4, 2026

The 62 Collins coverage notebook (version 0, untested) opens in Anaconda
Jupyter on Windows. It shows the proposed obstacle inventory and all 17
historical segments from the September 15 capture. The next planning step is
to review the whole yard, group the recorded segments into boundaries, and
decide where each polygon needs closing before setting entry and exit points.

**Launch the 62 Collins notebook directly from the repo.** Run this one line
in Windows PowerShell, then leave that window open while using Jupyter. Al
verified that it opened the notebook in Edge without a manual login.

```powershell
& 'C:\Users\al532\anaconda3\python.exe' -m notebook --port=8890 --ServerApp.root_dir=C:\Repos\tractor2025 'C:\Repos\tractor2025\field_testing\sites\62_Collins_multi_boundary_20260915\planning\20261207_coverage_inventory_and_segment_review.ipynb'
```

### 62 Collins mowing boundary and first perimeter pass

For mission planning, use the mowing-area perimeter polygons in
`field_testing/sites/62_Collins_multi_boundary_20260915/site_inventory/revisions/rev_003_20260926_REVIEW_ONLY/62_Collins_site_inventory_rev003_REVIEW_ONLY.geojson`
as the outer edge of the intended cut. In the 62 Collins multi-run replay
HTML tool, these polygons appear under **Map layers** as **Revision 3 candidate areas**.

Generate the first perimeter pass by offsetting the tractor's planned
centerline inward from that edge by half the 42-inch mower deck width:
**21 inches (0.5334 m)**. This places the outside edge of the nominal cut
at the mapped mowing boundary on straight sections, assuming the deck
is centered on the planned path. Check the area swept by the deck through
corners and near obstacles before finalizing the route.

Apply the offset when starting from the mowing boundary. An existing
mission path may already include that offset, so verify it before applying
another one.

### December 11 mission planning rule for turns next to obstacles

Review significant changes of direction against the mapped obstacles. For a
reviewed obstacle-adjacent turn, plan **0.30 m/s from 2 m before to 2 m after**
the change, measured along the route. Merge overlapping slow zones. Pure
Pursuit reads speed at its lookahead target, so carry the low speed in the
export past the protected exit by the maximum lookahead, rounded out to an
exported row, before allowing speed to rise. The slowdown and release use
projected route progress. Actual speed and swept clearance require review.

For the North mission, apply this rule to the Ring D bends between **D55–D56**
and **D57–D58** beside **OBS-NEW-006**, with the slow window starting at D53
and covering D59. The reviewed corners at D27–D28 and D137–D138 keep their
planned speed. Regenerate the route using the export cell in
`20261210_backyard_mission_planning.ipynb`.

## December 3 phone communication policy - merged on GitHub, Tractor01 configuration check pending

Al approved five-second time-only AUTO phone-loss tolerance, replacing 30 s/30 m.
Base bridge unit and field activation select TRACTOR_COMMUNICATIONS_DEGRADED=5S_TIME_ONLY.
The independent phone freshness threshold remains 500 ms. Timer starts when the
supervisor detects stale phone; elapsed >=5 s while stale latches Pause. No distance
limit or new phone-only speed cap. All other local safety checks must remain green.
The phone timer is separate from the shared heading/position assistance budget.
Brief reconnects retain the incident origin. Five continuously fresh and locally
healthy seconds clear an unexpired incident. A latched stop requires stopped Pause
acknowledgement. Manual phone loss still stops. Independent Pure Pursuit and Teensy
watchdogs are unchanged. No firmware change. Not installed or field validated.

The phone tolerance is the intended production startup behavior once
Tractor01's active systemd configuration selects 5S_TIME_ONLY. There is no
per-mission phone-tolerance activation. The field tool also selects this value.
Experimental assisted-pose settings are separate.

A Git pull updates files under /home/al/tractor2025. To check what Tractor01
actually uses, run `systemctl cat tractor-teensy-bridge.service` to identify
the active unit and drop-ins, then
`systemctl show tractor-teensy-bridge.service -p Environment` to see the
effective settings. If the active unit or drop-ins differ from the reviewed
configuration, update the relevant systemd files, reload systemd, and restart
the affected services while parked, engine off, blades off, handheld Pause.
Verify fresh bridge/phone status, communications_degraded_preauthorized=true,
and preflight. Old 30S_30M values fail closed with the new code unless the
approved configuration overrides them. The November/December boundary route
hash in the reviewed unit is for that boundary package. A new route needs its
own reviewed launch and route authorization. This policy change requires no
Teensy firmware flash.


## December 4 communication review and operator wording — documentation only

Phone policy implementation is committed/pushed as 68bc570; Tractor01 installation
and field verification remain pending. Check the active systemd unit and drop-ins
after pulling the repository. The five-second timer starts at supervisor detection of stale
phone, after the separate 500 ms freshness threshold. Phone-server session-recovery
countdown is not the supervisor motion allowance. A disconnected browser cannot
know current tractor output: never promise it is stopped or continuing from stale
telemetry. Fresh bridge output is authoritative. Current handheld recovery text can
mask bridge guidance; current generic stale-phone guidance incorrectly says remain
stopped even when bounded AUTO continuation is permitted. Al requests proposed
replacement wording for approval before any message/UI code changes.

December 2 phone review covers 12:24:56.640–13:11:35.159 Eastern: 14,030 accepted
commands, median/P95/P99 command interval 200/219/236 ms. Five gaps >500 ms:
0.877 s Pause, 1.426 s AUTO, 1.041 s Manual-to-Pause, 0.597 s Manual-to-Pause,
0.633 s Pause. Only one began in AUTO. Gaps measure application delivery, not
proven Wi-Fi disconnection. See analysis/20261202_assisted_boundary_auto/PHONE_LINK_REVIEW.md
under the Collins site for source details. Root transport cause is unresolved.

Latest executed boundary file: field_testing/sites/62_Collins_multi_boundary_20260915/
mission_plans/20261201_ASSISTED_POSE_BOUNDARY_DRAFT_UNTESTED/mission.txt.
It is byte-identical to the September 28 source boundary (SHA256 b47660b4c74d5e26ca5d9448f069fd7193c068cf62e3c0b62d5c083d9aed4d64).
Waypoint 1908 is file line 1908 (zero-based index 1907); inspect neighboring ordered
coordinates and the focused geometry replay before changing geometry. A forward
route review must check direction reversals and continuous feasible connectors,
not just individual three-point arc radii. Observed antenna circles do not establish
rear-axle geometry or obstacle/deck clearance. No route changes approved here.

## December 2 first-corridor geometry finding — review before another run

[Focused replay/report](field_testing/sites/62_Collins_multi_boundary_20260915/analysis/20261202_first_corridor_turn/README.md)
locates an exact180-degree coordinate-direction reversal at file waypoint1908
(index1907), progress380.856855m, positive1m/s. Outgoing path retraces61mirrored
waypoint pairs (~12.2m). No finite continuous forward radius can follow this
same-point cusp. Nearby non-cusp radius is roughly2m, wider than historical
hard-circle antenna traces; do not mislabel the cusp as an ordinary too-small arc.
Across it,2m arc-length lookahead yields a0.274m physical target chord and
0.142m unclamped pursuit radius at12:35:49.845; full-left saturation precedes the
12:35:51.995 corridor stop. AUTO resumed12:59:51.693 after Manual repositioning,
not proof of forward AUTO traversal of the cusp. November11 maximum progress
380.857m is corroborating repeated-location evidence.
No mission/controller/limits changed. Review continuous connector feasibility,
reference points, actual space and swept envelope before recommending another
attempt; raising legacy CTE threshold alone does not fix this ordered reversal.
Diagnostic comparison circles are not new route approval or obstacle clearance.

## December 2 offline mission review — completed

Downloaded full-day archive SHA2560c52bf752ce05150ac8854bdcf56d23631fb712516a3d2d36d5d74dcea9142cc,
all107 daily input hashes, seven segment manifests and eight phone logs verified.
[Replay and report](field_testing/sites/62_Collins_multi_boundary_20260915/analysis/20261202_assisted_boundary_auto/README.md)
show supported positive actual AUTO during heading-only, position-only and both-assisted
states:905samples (~45.25s),36 contiguous degradation sub-episodes. Estimated route
CTE maximum0.430m during assistance; encoder-assisted CTE is not independent truth.
Seven actual Auto stops were shared-allowance expiry, two were legacy abs(yt)>2m
corridor failures, one was phone-link freshness. Both corridor stops had healthy
GNSS:12:35:51.995 at progress380.857m (routeCTE0.980/lookahead2.188m),
13:04:58.990 at656.385m (routeCTE0.292/lookahead2.035m).
Actual Auto resumed after first corridor stop at12:59:51.693, not after second.
Progress662.586m later includes non-AUTO activity; no full mission completion.
Full findings, episode table, operator mode changes and authority distinctions
are in REPORT.md/EVENTS.md/analysis.json. No production policy/code changed in
this offline analysis. Review corridor metric and real speed settling before
changing limits; selected0.5m/s is not instantaneous physical speed.
Recorder metadata commit reflects recorder startup, not necessarily later pulls.

## December 2 field checkpoint — assisted activation passed

Al supplied initial and post-activation preflight PASS (12:21/12:22 Eastern),
including assisted position readiness, reviewed scales, calibrated IMU and both
encoders. This is stationary activation, not a completed AUTO field validation.
The morning delays are documented in
[startup findings](obsidian_vault/02-testing/20261202-startup-debugging-and-assisted-position-activation.md):
PID530 stty held the left port through all boot ownership checks; after it exited,
a service restart recovered41 samples by USB reauthorization. IMU calibration
then remained blocked by the +/-8-tick startup bound despite confirmed stillness;
Al approved +/-32 ticks/100ms (d02af34), and calibration/activation passed.
The stty launcher and underlying cold-boot silence remain unresolved. A fixed16s
calibration wait is brittle, but was not the demonstrated primary blocker here.
Al requests documentation/review, **no further code changes at this checkpoint**.
Read the current field context before suggesting service restarts or field steps.

## Latest direction — December 1 assisted position candidate

Al approved the next supervised boundary test with encoder-assisted position
in addition to IMU-assisted heading. **One shared 5-second time-only allowance,
0.5 m/s positive speed cap whenever either or both are assisted.** This supersedes
the heading-only requirement for continuous RTK Fixed **only when the new package
is explicitly enabled**. Default boot and heading-only operation remain separate.
No new service or Teensy firmware. Not installed or field validated yet.

Read [the assisted-pose field package](field_testing/sites/62_Collins_multi_boundary_20260915/mission_plans/20261201_ASSISTED_POSE_BOUNDARY_DRAFT_UNTESTED/README.md).
Use the existing field tool with **both `--boundary-auto --position-assisted`**
for verify, engine-off enable, dashboard and rollback. It selects the byte-identical
boundary, loads the reviewed November 19 scales (left 11324.463159335863 ticks/m,
right 11303.42226070444 ticks/m), and checks package/runtime/calibration identity.
The old commands without the added flag select heading-only behavior.

`calc_publish_position.py` owns acquisition and pose output; its internal
`position_model.py` now aligns signed cumulative wheel distances to a common
sample time and propagates from the last Fixed GNSS anchor using gyro-aligned
heading. This is not another process. No odometry extrapolation. Fresh valid
continuous wheels, reviewed scales, fresh calibrated IMU and a post-gap Fixed
anchor are required. Missing distance is never zero travel. Healthy native GNSS
heading may anchor the gyro during position assistance. Both sources confirmed
for 5 s reset the shared incident; briefly recovering either does not renew it.
The supervisor independently enforces statement age, allowance and speed cap,
then retains the existing stopped-Pause acknowledgement. Manual/leases/E-stop unchanged.
Preflight adds **Assisted position readiness** for this opt-in mode.

129 targeted software tests passed; 29 eligible December 1 4.9-second position
masks gave endpoint disagreement median 0.094 m/P95 0.222 m/max 0.235 m versus
recorded Fixed GNSS, using existing scales without fitting. Reconstructed source
timing, wheel slip and antenna lever arm remain limitations; not field commissioning.
See [replay evidence](field_testing/sites/62_Collins_multi_boundary_20260915/analysis/20261201_assisted_position/REPORT.md).

Handheld reads additive bridge `operator_guidance`: sensor waiting, stability,
assistance time/source, ready, or blocked route. Only fresh controller display
fields may provide distance/bearing/required facing heading to an unambiguous
same-phase resume point inside the existing next-2-m progress window. Advisory
Manual reposition only, no path-clearance guarantee or automatic return. Stale
guidance suppressed; actuator/link faults retain priority. Reload handheld page
after update. Browser/field message layout and actual response need validation.
Pursuit CSV adds position source, shared assistance age, anchor age and wheel age.
Raw GNSS UDP copies remain unchanged; control consumes navigation.json, not Float coordinates.
Earlier dated Phase 1/no-position-assistance statements below are historical.

## Working Directory
Use the permanent checkout for the machine running Codex:

- Windows: `C:\Repos\tractor2025`
- RPi5NAS: `/home/al/repos/tractor2025`
- Tractor01 runtime checkout: `/home/al/tractor2025`

Do not confuse a Codex worktree, temporary cleanup clone, or historical
`tractor2025-rpi-lease` path with the production checkout. GitHub `main` is the
source of truth. Tractor01 pulls from GitHub. Make changes in the development
checkout.

### Synchronize the development checkout, GitHub and Tractor01

Al wants all three checkouts on the same published commit, with all intentional
project changes committed. Start by reviewing modified and untracked files.
Include the files that belong to the project, along with their source inputs and
documentation. Keep machine-local databases, caches and notebook checkpoints out
of the commit. A matching HEAD alone only compares committed snapshots. A
one-file push is appropriate only for an explicitly scoped delivery.

On Windows, review the working tree, fetch GitHub, stage the intended project
changes, review the staged diff, commit and push main. If GitHub has commits
the local branch lacks, reconcile that history before pushing. Preserve local
edits when doing so. Check HEAD against GitHub main after pushing.

When Tractor01 is powered on, connected and parked with engine and blades off
and handheld Pause, check its repo-sync boot result and working tree. If a clean
checkout is behind, use `git pull --ff-only origin main` in
`/home/al/tractor2025`. If it is dirty or diverged, review its local changes
before updating. Compare all three full commit hashes and check working-tree
status. If Tractor01 is offline, call out that its sync remains pending.

Repository sync copies tracked files. A running service needs to reload or
restart when it must pick up changed code or settings. systemd unit/drop-in
changes outside the checkout have their own configuration update and verification
step. For a Teensy firmware change, compile the reviewed revision, upload it to
the Teensy 4.1, and verify the reported firmware identity.

For any live Tractor01 field work, read
`field_testing/TRACTOR01_CURRENT_FIELD_CONTEXT.md` before suggesting commands.
That file contains the current production paths, service owners, dashboard
semantics, preflight command, and operator-confirmed live-system automation.

## Who I Am
Al — hobbyist robotics developer. Not a professional software engineer.
Walk me through processes step by step when needed.

## Repository placement and date-reference policy — November 20, 2026

The immediate contents of production source folders, such as `tractor_rpi/`
and `tractor_teensy/src/`, should identify current production entry points and
their required runtime modules. Do not leave superseded versions, ad hoc tools,
test programs or undeployed candidates beside the current production code.
Dedicated documentation, field-evidence and tooling folders keep their own roles;
this rule does not make `field_testing/` or `obsidian_vault/` production-code folders.

- Put standalone maintenance/export utilities in a named `tools/` subfolder,
  tests and uninstalled experiments in `testing/`, and superseded implementations
  in `archive/`. Use a named `variants/` subfolder for another hardware platform;
  a different hardware variant is not necessarily retired software.
- Preserve a date reference in each code file's filename or dated header/docstring.
  Use stable names for canonical production modules when services/imports require
  them; dates in headers preserve the requested visible history without repeatedly
  changing service paths. Record creation/change/relocation dates accurately;
  a housekeeping review date is not field validation or commissioning.
- Before moving a file, trace service commands, imports, launchers, tests,
  provenance/source-hash code and relative paths. A dated/old-looking file that
  production imports is still a runtime dependency. Update affected callers/tests
  and verify them; never leave root-level compatibility stubs merely to conceal
  an incomplete move.
- Preserve historical evidence and hashes. Record old/new paths and original
  hashes for moves; do not rewrite raw captures or historical audit manifests to
  pretend a file always lived at the new path. Keep current guidance discoverable
  while clearly labelling historical setup instructions.
- Document any necessary temporary exception explicitly. Currently
  `tractor_rpi/field_test_logger_20260828.py` remains at its frozen mission-package
  path until those packages receive a separate reviewed migration. It is not a
  second boot recorder and must not run against the boot recorder's UDP 6009.
- File organization in the development checkout does not install software,
  restart services or authorize motion. Synchronize reviewed changes through
  GitHub before any separately approved Tractor01 update.

See [the RPi folder inventory](tractor_rpi/README.md) and
[November 20 relocation record](tractor_rpi/archive/RELOCATION_20261120.md).

## The Robot Project
Autonomous outdoor robot on a **Cub Cadet XT1 LT42 EFI** riding mower chassis.
Full documentation: `obsidian_vault/00-project-overview.md`

### Hardware Summary
| Component | Details |
|-----------|---------|
| Low-level controller | Teensy 4.1 — steering PID, transmission, RPi command lease, e-stop relay |
| Primary compute | Raspberry Pi 5 — navigation, GPS, teleoperation |
| Steering | IBT-2 H-bridge, PID (kp=1.0, ki=0.0, kd=0.0), pot feedback A9 |
| Transmission | Pololu JRK G2 21v3 linear actuator, 10-bucket system, commissioned neutral=2836 |
| GPS | 2× ArduSimple ZED-F9P RTK moving-base pair; JSON published at 20 Hz and RELPOSNED heading at approximately 5 Hz |
| Retired hardware | NRF24 is no longer physically used on Tractor01; do not add it to the production build |
| Camera | OAK-D stereo (WebRTC teleoperation) — DepthAI must stay at 2.30.0.0 |
| LED tower | PCA9685 via I2C, channels 8–12 |

### Robot RPi Connection (onboard the tractor)
- Hostname: `raspberrypi` | User: `al`
- Production field Ethernet: `192.168.8.20/24`, GL router gateway `192.168.8.1`
- ZeroTier IP: `192.168.193.76`
- Serial bridge: `460800 baud` USB (`/dev/teensy`)
- Reachable from the dev NAS over ZeroTier (`192.168.193.x` network).

### RPi Command Modes
| Mode | Value | Behavior |
|------|-------|----------|
| Pause | 0 | Transmission neutral, steering hold |
| Manual | 1 | Signed drive percent and normalized steering from the RPi arbitrator |
| Auto | 2 | Calibrated m/s and normalized steering from the RPi arbitrator |
| E-stop | 3 | Latches the Teensy software e-stop relay output |
| Reset Pause | 4 | Clears the software e-stop only as a zero Pause command |

### UDP ports and duplicate feeds

Ports **6002, 6009, 6010 and 6013 deliberately receive the same raw GNSS JSON
snapshot at approximately 20 Hz**. Each unicast consumer has its own socket/port;
sharing a unicast receive socket would make consumers contend for packets rather
than reliably give every consumer a copy. The recorder captures ONE GNSS feed,
not four duplicate recordings. These ports still carry raw GNSS, not the
experimental IMU/encoder pose. Native heading updates are approximately 5 Hz;
a repeated 20 Hz snapshot is not a new independent heading measurement.

| Port | Content |
|------|---------|
| 6002 | Dedicated 20 Hz raw GNSS copy for the Teensy bridge/safety selection |
| 6003 | Combined Teensy, command-lease, and RPi-arbitrator status broadcast |
| 6004 | Legacy `cmd_vel` input; production arbitrator rejects/bypasses it as a motion authority |
| 6009 | Dedicated 20 Hz raw GNSS feed; sole current owner is the continuous telemetry recorder |
| 6010 | Dedicated 20 Hz raw GNSS feed for Pure Pursuit; fused pose has NOT replaced it |
| 6011 | Mission-dashboard Pause/resume control |
| 6012 | Pure Pursuit dashboard telemetry |
| 6013 | Dedicated 20 Hz raw GNSS copy for the mission dashboard |
| 6014 | Authenticated phone intent to the RPi safety arbitrator |
| 6015 | Pure Pursuit proposal and health feed to the RPi safety arbitrator |

### Current Firmware

**Left encoder update prepared December 1:**
`tractor_rpi/testing/encoders/left_teensy32/src/main.cpp` now retries initial
0x40/0x43 discovery every 2 s indefinitely and emits trap-friendly
`ERR,L,<ms>,address_discovery_wait ...` until exactly one sensor validates.
It emits no ENC while waiting, locks the selected address thereafter and
re-baselines before movement output. Identity `left_encoder_dual_address_20261201`.
Pi parser already records these errors; readiness/calibration remain failed until
real samples arrive. Both build targets compiled and 11 upload/parser/parity tests
passed. Al uploaded it December 1 and verified regular 10 Hz ENC,L output at
0x40. Delayed-sensor retry and cold-boot reliability remain unverified. This
supersedes the earlier one-time
startup locked-failure behavior for this candidate. No main Teensy firmware change.
| Board | File |
|-------|------|
| Tractor Teensy 4.1 (commissioned on hardware) | [`tractor_teensy/src/teensy_main_20261110.cpp`](tractor_teensy/src/teensy_main_20261110.cpp), firmware identity `teensy_main_20261110_rpi_command_lease_v5` |
| Canonical build configuration | [`tractor_teensy/platformio.ini`](tractor_teensy/platformio.ini); it selects only the consolidated production source |
| Retired NRF handheld | Historical source remains under `radiocontrol_nrf24radio/`, but the radio is not physically used and has no production command authority |

The commissioned v5 firmware was compiled and uploaded from GitHub `main`
commit `755bde9` on 2026-11-11. It implements steering PID and response watchdog,
JRK transmission control and diagnostics, 500 ms RPi command lease, session and
sequence validation, Pause/Manual/Auto/software-E-stop/guarded-reset modes, and
telemetry including JRK VIN millivolts. Commissioned steering values are right
`191`, center `525`, and left `885`; JRK neutral is `2836`.

### Active development focus — November 19, 2026

- Consolidated producer, bridge and continuous recorder were installed November 18
  and exercised in a November 19 manual run. Canonical preflight is now
  `python3 -m tractor_rpi.tractor_preflight`; see the startup section below.
  This is evidence of manual acquisition, not unattended boot reliability or
  validation of a fused navigation pose.
- Analyze the verified November 17 and November 19 runs: wheel signs/scales,
  IMU heading prediction, source timing, GNSS health, and hard-turn geometry.
- Prepare a supported pose contract for Pure Pursuit while keeping estimation
  separate from motion authorization. The current pose remains shadow-only and
  `valid_for_control=False`; all four GNSS ports retain their raw schema.
- Revised November 30 assisted-heading policy: **0.5 m/s speed cap**, **5-second
  time-only limit** from loss; no distance budget. This supersedes November 25's
  10 seconds and the earlier 3 m/30 s/0.3 m/s. Lower commands and zero stay lower.
  Independent freshness/lease limits remain unchanged. Phase 1 implements heading
  assistance; Phase 2 position assistance remains pending.
- JRK VIN is now captured with raw status by the continuous recorder. The older
  independent battery logger remains uninstalled; it is not an additional source.
- IBT-2 Gen2 wiring remains planned but not implemented.

### Known Issues
1. Voltage alone cannot distinguish the engine alternator from an external battery charger.
2. All grounds must be tied — previous Teensy damage from 328Ω between Teensy and JRK G2 grounds
3. DepthAI must stay at version `2.30.0.0` (3.0 is incompatible)
4. IBT-2 overcurrent latch — reset by pulling motor fuse 5 sec; R_EN/L_EN hardwired to 5V currently
5. Pixel hotspot MAC randomization can cause WiFi failures — clear `802-11-wireless.bssid` if needed.
6. Left encoder Teensy 3.2 USB serial `5879620` repeatedly enumerates after a cold
   Pi boot but sends no serial rows. Rebinding cdc_acm did not help; targeted USB
   deauthorization/reauthorization restored output without reflashing or resetting
   its running device clock. Revised automatic pre-start recovery was installed
   December 1 and restored 41 advancing samples on a service restart. It acts
   only on silence, once per completed check/recovery per boot; a fresh cold boot
   with that revision remains unverified. Firmware loss is not established.
   Never hardcode ttyACM numbers.
7. GNSS Float persisted despite fresh corrections and about 31 used satellites.
   Recovery followed service/base restarts in different trials; no isolated root
   cause is established. A November 19 move to less perceived multipath coincided
   with healthy GNSS, but does not prove causation. Do not diagnose by satellite
   count alone or repeatedly restart healthy services.
8. Pi power/CPU logger source was located November 19 at `/usr/local/bin/pilog.sh`.
   Original capture and installed daily-storage source are under
   `tractor_rpi/setup/pilog/`. Installed November 19; output is now under `/home/al/field_logs/YYYY-MM-DD/`. This script sends a boot ntfy only; the
   reported repeated runtime alerts remain untraced.

---

## Observed hard-turn capability — November 17 and 19, 2026

Read the [hard-turn radius and IMU review](obsidian_vault/02-testing/20261120-hard-turn-radius-and-imu-review.md)
before using turning dimensions. November 19 operator-selected circles give
**right GPS antenna-path radii 1.067–1.079 m** and **left 1.174–1.226 m**;
the 1.226 m left circle has GNSS losses and only about 235 degrees of sampled
Fixed-position coverage, so it is less well constrained. The last two left
circles are 1.174 and 1.176 m. Earlier November 17 settled laps gave left
1.172–1.197 m and right 1.049–1.057 m; the linked record preserves both runs,
exact selections, fit method, quality flags, IMU turn rates and source provenance.
These are observed position-antenna traces, not surveyed rear-axle radii,
guaranteed minimum radii or whole-tractor/deck swept clearances. Do not silently
replace existing mission planning radii or margins from this evidence.

## Current Tractor01 Production Software

Treat this as the current key-program inventory. Confirm installed unit contents
against these repository files before changing services because the RPi may not
yet have pulled the newest `main` commit.

### Boot services and persistent processes — installed November 18

| Service | Repository source | Role |
|---|---|---|
| `calc-publish-position.service` | `tractor_rpi/setup/calc-publish-position.service`; `tractor_rpi/calc_publish_position.py` | Owns both F9Ps, IMU and encoder acquisition; forwards external RTCM; publishes four unchanged raw GNSS copies and records experimental pose via IPC. Alias `rtcm-server.service` refers to this same unit. |
| `tractor-teensy-bridge.service` | `tractor_rpi/setup/tractor-teensy-bridge.service`; installed checkpoint `tractor_rpi/teensy_serial_bridge_rpi_arbitrator_20261104.py`; prepared entry point `tractor_rpi/teensy_serial_bridge_rpi_arbitrator_20261211.py` | Sole `/dev/teensy` owner at 460800 baud and RPi safety selection. Alias `tractor-rpi-arbitrator.service` is the same unit. |
| `tractor-mission-dashboard.service` | `tractor_rpi/setup/tractor-mission-dashboard.service`; `tractor_rpi/pure-pursuit/mission_dashboard_20261211.py` | Prepared boot dashboard, Startup page, and operator launch of reviewed active missions. |
| `tractor-phone-arbitrator.service` | Frozen November 4 package unit; `tractor_rpi/testing/webrtc/wifi_rpi_arbitrator_control_20261104.py` | Local authenticated TLS phone control, accepted-command logs, UDP 6014 intent and best-effort ntfy notices. Depends on bridge through its alias. |
| `tractor-telemetry-recorder.service` | `tractor_rpi/setup/tractor-telemetry-recorder.service`; `tractor_rpi/telemetry_recorder.py` | Independent continuous boot recorder; owns UDP 6009, listens to status 6003 and router TCP 6005, accepts sensor/event/pose IPC. |
| `tractor-startup-preflight.service` | `tractor_rpi/setup/tractor-startup-preflight-consolidated.service`; `tractor_rpi/tractor_preflight.py --startup` | One-shot readiness wait, full checks, dated local report and best-effort notices. Does not grant motion or automatically retry a completed failure. |
| `zerotier-one.service` | OS package | Maintenance, base access and evidence transfer; local router remains primary phone-control path. |
| `pilog.timer` / `pilog.service` | `/usr/local/bin/pilog.sh`; captured source and prepared replacement in `tractor_rpi/setup/pilog/` | Pi 5 V/throttling, load averages, ARM MHz and temperature CSV. Daily `/home/al/field_logs/YYYY-MM-DD/`; legacy logs archived and independently verified. |

The retired **`teensy-bridge.service` remains masked**. Do not confuse it with
`tractor-teensy-bridge.service`. Legacy `tractor-wifi-control.service`,
`tractor-wifi-direct-mission.service` and `tractor-wifi-recovery.service` stay
inactive. Exactly one process owns each serial device. Installed consolidation
backup: `/var/backups/tractor-consolidation-20261118T181841Z`.

### Program/module boundaries

- `calc_publish_position.py`: background readers for base GPS, heading GPS, IMU,
  left encoder, right encoder and RTCM forwarding; an additional readiness thread
  queries recorder windows every 0.5 s. IPC publishing has its own bounded worker.
  The scheduled 20 Hz main loop calls **`ingest_gps()`**, **`ingest_imu()`**,
  **`ingest_encoders()`**, `update_pose()`, `assess_pose_quality()`,
  `publish_navigation_if_due()` and `queue_diagnostics_if_due()`. Queue draining
  retains native samples and processes them by monotonic source time. RTCM byte
  forwarding is a separate function/thread so it does not block the pose loop.
- `position_gnss_protocol.py`: wire decoding; `imu_sensor.py`: sensor scaling/yaw
  helpers; `position_model.py`: explicit sensor quality/calibration and shadow pose.
- `telemetry_ipc.py`: bounded Unix socket, sequencing/ACK/deduplication and read-only
  query windows at `/run/tractor-telemetry/recorder.sock`. It is not a new UDP port.
- `telemetry_recorder.py`: capture/rotation/recent windows; `field_telemetry_schema.py`:
  compatible field-CSV mapping; `tools/export_telemetry_run.py`: verify closed manifests
  and export explicit time windows. Preflight queries recorder data rather than
  taking UDP 6009 away from the recorder.
- Pi `get_wifi_info()` was intentionally omitted from the replacement producer.
  GL-router signal information is a separate recorder input on **TCP 6005**.
  External base corrections arrive on **TCP 6001**, not UDP.

### High-level system design

```mermaid
flowchart TD
    Base[External RTK base] -->|TCP 6001 RTCM| Position[calc_publish_position.py - internal position_model.py calculations]
    Position -->|Corrections to Base-Link USB| Pair[Base-Link F9P and Heading F9P]
    Pair -->|Position and relative heading USB| Position
    IMU[ISM330DHCX I2C bus 1 address 0x6b] --> Position
    L[Left Teensy 3.2 serial 5879620] --> Position
    R[Right encoder serial F5CB3C7E51514A4E43202020FF142006] --> Position
    Position -->|Raw GNSS UDP 6002| Bridge[tractor-teensy-bridge process - internal rpi_safety_supervisor_20261031.py decision]
    Position -->|Raw GNSS UDP 6009| Recorder[Continuous telemetry recorder]
    Position -->|Raw GNSS UDP 6010| PP[Pure Pursuit proposal controller]
    Position -->|Raw GNSS UDP 6013| Dashboard[Mission dashboard]
    Sync[Boot Git sync] -->|Current boot result| Dashboard
    MissionFile[Reviewed mission TXT files] -->|Selected preview| Dashboard
    Dashboard -->|Start Mission| RunFile[Saved preview bytes and run identity]
    RunFile -->|Ordered route at launch| PP
    Position -->|IMU encoders shadow pose events via Unix IPC| Recorder
    Router[GL router telemetry] -->|TCP 6005| Recorder
    Phone[Local TLS phone control] -->|UDP 6014 intent| Bridge
    PP -->|UDP 6015 proposal, health and run identity| Bridge
    PP -->|UDP 6012| Dashboard
    Dashboard -->|UDP 6011 Pause or resume request| PP
    Bridge -->|CRC RPICMD session sequence and lease| Teensy[Tractor Teensy 4.1]
    Teensy -->|STEER TRANS RPI_CTL SYS| Bridge
    Bridge -->|UDP 6003 status broadcast| Recorder
    Bridge -->|UDP 6003 status broadcast| Dashboard
    Recorder -->|Read-only IPC observations| Preflight[Canonical startup or manual preflight]
    Preflight -->|Dated report| Logs[Daily field logs outside Git]
    Recorder --> Logs
    Preflight -->|Best-effort notices| Ntfy[ntfy]
    Phone -->|Local-control URL notice| Ntfy
    Logs --> Replay[Verified offline replay and analysis]
    PoseFile[Opt-in Phase 1 navigation.json in RAM - same boot - age at most 250 ms]
    Position -->|GNSS or encoder position; F9P, IMU or position-derived heading| PoseFile
    PoseFile -->|Opt-in supported pose| PP
    PoseFile -->|Direct pose status to internal safety supervisor| Bridge
    North[North handoff - 5 s IMU window and 0.5 m/s assisted cap] -.-> Position
```

The historical December 2 boundary launcher passes both files to Pure Pursuit and configures
the dashboard to read the same pair. The mission TXT supplies coordinates,
heading, lookahead and speed in route order. The audit CSV supplies one phase
label per waypoint for display and same-phase reacquisition. Pure Pursuit accepts
the audit as an optional input. The existing boundary launcher and dashboard
expect it for their boundary packages. The active mission dashboard
uses only the selected route TXT. Pure Pursuit retains its heading, distance and
forward-progress reacquisition limits.

Use `navigation.heading_source` in the recorded pose stream to identify the
selected heading on North. The legacy pursuit CSV labels both assisted heading
sources as `IMU_ASSISTED`. The
[steering prediction and retained-heading proposal](obsidian_vault/05-future-ideas/20261214-steering-aided-heading-and-pause-resume.md)
captures future work for a later field test.

`field_testing/tools/build_62_collins_perimeter_field_test_20260928.py` is the
offline builder that generated the September 28 route and audit reused by the
December 2 package. The field launcher uses those saved outputs. The North
mission TXT is exported by `20261210_backyard_mission_planning.ipynb`.

### November 25 agreed ownership and Phase 1 candidate

**Current November 30 direction:** Al selected the previously driven full
boundary for supervised blades-OFF Auto, with IMU assistance for less than
**5 seconds**, capped at **0.5 m/s** during assistance. RTK Fixed position is
mandatory. Latest healthy native GNSS anchors are aligned with the gyro yaw at
their source decode time; expose both correction age and GNSS-anchor measurement
age. EKF OFF. No firmware, route geometry, steering gains or raw UDP schema change.
The new opt-in `--boundary-auto` on the existing Phase 1 tool selects the full
3,462-waypoint, approximately 690 m previously driven route and matching bridge
hash. The older 30 m package remains held. See the
[boundary Auto checklist](field_testing/sites/62_Collins_multi_boundary_20260915/mission_plans/20261130_IMU_BOUNDARY_AUTO_DRAFT_UNTESTED/README.md).
This is a prepared field test, not commissioned assisted navigation or an installed
Tractor01 change. CTE/actual Auto steering is the success measure. Added
`route_cross_track_err_m` measures estimated rear axle distance to active route;
legacy `cross_track_err_m` is lookahead lateral offset. Existing corridor threshold
is unchanged; no new CTE limit was approved. Log heading source, assistance elapsed,
selected/proposed commands and steering feedback. Heading-only error is diagnostic.
Al identifies the 14:38:06 loss as expected covered-parking degradation near wood
roof/metal on an overcast day; physical cause is not isolated. Keep it separate
from open-route tests, not erased from evidence. Earlier notes below record the
historical ten-second observation policy and do not override this decision.

**Latest November 29 decision:** wheel/steering models added negligible heading
improvement in the tested replay. Defer their heading fusion and leave EKF OFF
for the next Manual test. `--latest-heading-anchor` on the existing field tool's
`enable` action sets `TRACTOR_LATEST_HEADING_ANCHOR=1` and
`TRACTOR_EKF_OBSERVATION=0` for the producer only. It updates the gyro fallback
anchor once per new native heading while the established Fixed-position and
heading-quality gates pass. Healthy GNSS remains selected directly; raw GNSS
ports are unchanged. The original 30 m Auto hold remains; November 30 revises
the assisted allowance to 5 seconds for the selected boundary test. Default source behavior
remains five-second anchors. See the current
[Manual field checklist](obsidian_vault/02-testing/20261129-next-field-test-latest-gnss-imu.md).
129 targeted tests passed; Tractor01 installation/field validation are pending.

**November 29 EKF observation candidate:** the existing position producer now
supports opt-in `TRACTOR_EKF_OBSERVATION=1`. Internal classes in
`position_model.py` record gyro/GNSS EKF, nominal wheel/steering EKF and a
latest-GNSS-anchor predictor in the existing recorder's pose IPC. No new service,
thread, port or device owner; no candidate replaces navigation or grants motion.
Healthy GNSS remains the selected heading. Default observation is OFF. Candidate
faults disable only observation. Model geometry/noise/correlation remain
provisional and all candidate outputs have `valid_for_control=False`.
Seven offline masked windows gave typical/worst maximum disagreements of
2.30/7.25 degrees for gyro/GNSS EKF, 2.27/7.23 with nominal models, versus
2.56/6.26 for latest-anchor prediction. This is mixed evidence, not validation.
Auto remains held. See
[`20261129-ekf-heading-offline-and-manual-observation.md`](obsidian_vault/02-testing/20261129-ekf-heading-offline-and-manual-observation.md)
for activation, recording checks, limitations and the next Manual-only run.
Code is prepared on the development machine, not installed or field validated.

The [reviewed condition sheet](obsidian_vault/02-testing/20261125-error-condition-tracking.xlsx)
now has 15 conditions; rows 17-22 were removed at Al's request. Removing the
separate proposal row does not remove existing proposal freshness/sequence/range
checks. Condition ownership is:

- `calc_publish_position.py`: GPS RTK, GNSS heading, IMU and encoder checks;
  publish pose source/support/timing. `position_model.py` is its internal
  calculation module for hardware-free replay, not a second service.
- `rpi_safety_supervisor_20261031.py`: assisted-pose allowance, CTE and joined
  command/feedback health; runs inside `teensy_serial_bridge_rpi_arbitrator_20261104.py`.
  `rpi_arbitrator_inputs_20261031.py` measures inputs; no rename is planned.
- `pure_pursuit_controller_20261022.py`: steering/speed proposals and CTE;
  `pure_pursuit_arbitrator_feed_20261031.py` remains its proposal transport.
- `wifi_rpi_arbitrator_control_20261104.py`: authenticated handheld intent.
- `teensy_main_20261110.cpp`: actuator protections and independent 500 ms lease.
  Firmware is unchanged. Dedicated transmission-response watchdog remains pending.
- `telemetry_recorder.py`: capture; `tractor_preflight.py`: readiness, not
  continuous runtime authority. Dashboard remains a presentation role.

**Prepared November 25; not deployed or field validated.** Default startup retains
the raw-GNSS path. Explicit `TRACTOR_PHASE1_SUPPORTED_POSE=1` enables the producer's
atomic `/run/tractor-position/navigation.json` and direct supervisor input.
Pure Pursuit requires `--phase1-supported-pose` and proposal-only mode. No new
service or UDP port: 6002/6009/6010/6013 still carry unchanged raw GNSS. Same-boot
identity, finite coordinates and statement age <=250 ms are required.

Phase 1 requires fresh RTK Fixed position. Healthy heading uses GNSS; loss uses
continuous calibrated IMU prediction between five-second healthy GNSS anchors.
Assisted motion caps speed at 0.5 m/s (lower commands and zero stay lower). At elapsed assistance >=5 s,
the supervisor latches Pause, with no distance budget. Loss time is separate from
last correction time. Brief recovery does not reset the incident; five seconds
of confirmed heading clears an unexpired producer incident. A latched supervisor
still needs the existing stopped, fresh operator-Pause acknowledgement. Manual,
E-stop and local leases remain unchanged. Phase 2 will use the same speed/time
policy for encoder-assisted position; it is not enabled for control here.

IMU reader failure now reports unavailable and keeps healthy GNSS acquisition
running; no moving recalibration/recovery is added. Recorded shadow snapshots
retain `valid_for_control=False`; the opt-in navigation contract is separate and
recorded alongside shadow pose through the same recorder IPC.

81 targeted software tests passed. November 19 replay produced 58 complete
10-second heading masks, with worst GNSS disagreement 19.43 degrees. This is an
accuracy concern, not a validation pass. Assisted Auto launcher is held; the
original field mission is observation-only Manual capture with 6 s and 12 s
software heading masks, preserving raw GNSS for comparison. See the
[field package](field_testing/sites/62_Collins_multi_boundary_20260915/mission_plans/20261125_PHASE1_HEADING_DRAFT_UNTESTED/README.md)
and [Phase 1 handoff](obsidian_vault/02-testing/20261125-phase1-heading-handoff.md).
Do not bypass the original package hold or describe software tests as field commissioning.
The separately selected November 30 boundary package is now the prepared Auto test.

### Startup sequence, waits, Pause and notices

**Status reviewed December 2, 2026:** Al installed the revised left-encoder
startup helper/drop-in December 1. Its service-restart journal reported
`LEFT_RECOVERED`, initial bytes=0, final samples=41 and distinct_clocks=41.
Subsequent initial and post-activation preflights passed. This proves one
successful automatic pre-start recovery, not reliable fresh cold-boot behavior.
No startup behavior is changed by this documentation update.

The installed [20-left-encoder-startup.conf](tractor_rpi/setup/20-left-encoder-startup.conf)
adds root-only `ExecStartPre` execution of
[left_startup_20261130.py](tractor_rpi/tools/encoders/left_startup_20261130.py)
before `calc_publish_position.py` starts. The producer itself still runs as `al`.
The existing Heading-F9P pre-start hook runs first; an F9P hook failure therefore
prevents the left helper and producer from being reached on that start attempt.
The producer start timeout with this drop-in is 180 s.

The helper checks that the producer has no main process, discovers only left USB
serial **5879620** with vendor/product **16c0:0483**, and waits through up to eight
ownership checks with 2 s spacing if necessary. It retains `fuser` exit/output
and PID/process-name evidence. Device discovery waits up to approximately 10 s.
It then probes serial output for **4 s** at 115200 baud:

- Any bytes, including ERR/banner/malformed output: **no USB reconnect**.
  Three distinct sample clocks produce `LEFT_REPORTING`; other bytes produce
  `LEFT_BYTES_WITHOUT_HEALTHY_SAMPLES`. Neither substitutes for preflight.
- Complete silence with the port still unowned: dynamically find the same USB
  device, reverify identity, write `authorized=0`, wait **2 s**, then
  `authorized=1`. Rediscover/recheck ownership and probe another **4 s**.
  At least three distinct sample clocks give `LEFT_RECOVERED`; otherwise it
  reports unhealthy/missing/ownership failure.
- Producer active, owner present, missing device or failed initial probe:
  skip without forcing access. Ownership/missing-device/initial-probe skips
  release the marker so a later start can assess again.

The marker `/run/tractor-position/left-encoder-startup-checked-20261201` survives
service restarts and disappears on reboot. A completed assessment, including
receiving error bytes, or a USB recovery attempt consumes this boot's opportunity:
later service starts normally report `ALREADY_CHECKED_THIS_BOOT`. There is no
running reset loop. A failed recovery does not automatically retry on every
service restart. An unexpected helper exception is reported as
`LEFT_STARTUP_CHECK_FAILED`; inspect the journal rather than assuming a retry.
The helper exits successfully even when the encoder remains unhealthy so that
GNSS acquisition can start; encoder/calibration/preflight checks still fail.

This is the same Linux USB deauthorization/reauthorization used manually,
**not guaranteed electrical power removal, MCU reset, firmware upload or I2C
reconfiguration**. Firmware 0x40/0x43 discovery retry is a separate mechanism.
Only the identity-verified left device is targeted; not the hub or main Teensy.
Git pull alone does not install a missing drop-in. See
[startup recovery instructions](tractor_rpi/setup/LEFT_ENCODER_STARTUP_20261130.md).

### Startup checks and script ownership diagram — December 2, 2026

This complements the high-level system diagram. Branches run concurrently where
systemd permits; arrows into preflight indicate ordering/data dependencies,
not proof that each source is healthy. Keep engine OFF, tractor stationary,
blades OFF and handheld PAUSE throughout startup/calibration. PASS and notices
do not authorize motion.

```mermaid
flowchart TD
    Boot["RPi boot: filesystems, udev and network ordering"]
    Boot --> Recorder["tractor-telemetry-recorder.service<br/>telemetry_recorder.py<br/>Daily files and recorder IPC start independently"]
    Boot --> Bridge["tractor-teensy-bridge.service<br/>teensy_serial_bridge_rpi_arbitrator_20261104.py<br/>Own main Teensy, send Pause, verify acknowledgement and lease"]
    Boot --> Heading["calc-publish-position.service: first ExecStartPre<br/>configure_dual_f9p_5hz_profile_20260923.py<br/>Wait devices up to 30 s; RAM write, ACK, 22-value readback"]
    Recorder --> Heading
    Heading --> HPass{"Heading startup verified?"}
    HPass -->|No| HFail["Producer start fails; inspect journal<br/>Left helper not reached on this attempt"]
    HPass -->|Yes| Left["20-left-encoder-startup.conf: next ExecStartPre<br/>left_startup_20261130.py as root"]
    Left --> Once{"Already checked or recovery attempted this boot?"}
    Once -->|Yes| Skip["Report skip or result; allow GNSS startup<br/>Preflight still checks actual encoder health"]
    Once -->|No| Identify["Producer absent; find serial 5879620<br/>Verify identity; wait/check serial ownership"]
    Identify --> Free{"Device present and port unowned?"}
    Free -->|No| Retry["Report skip; release unused opportunity<br/>No forced USB operation"]
    Retry --> Skip
    Free -->|Yes| Probe["probe(): read serial for 4 s"]
    Probe --> Bytes{"Any bytes received?"}
    Bytes -->|Yes| NoReset["No reconnect, including ERR/banner bytes<br/>Report samples or unhealthy bytes; mark checked"]
    Bytes -->|No| Reset["Recheck ownership and identity<br/>authorized=0; wait 2 s; authorized=1"]
    Reset --> Reprobe["Rediscover and check ownership; probe 4 s<br/>LEFT_RECOVERED or failure; attempt consumed"]
    NoReset --> Skip
    Reprobe --> Skip
    Skip --> Producer["calc_publish_position.py<br/>Read F9Ps, RTCM, IMU and both encoders<br/>Record raw samples; publish raw GNSS"]
    Producer --> Cal["BootPositionApp + internal position_model.py<br/>Engine-off armed; fresh Pause, PWM 0, JRK neutral 2836<br/>Fixed speed at most 0.05 m/s and quiet valid wheels for 3 s<br/>Then 1 s settling and 10 s gyro calibration"]
    Bridge --> Cal
    Cal --> Anchor["position_model.py: heading alignment and pose quality<br/>Default 5 s anchors; field package uses latest native anchors<br/>Phase 2 opt-in requires reviewed scales and continuous odometry"]
    Bridge --> Phone["tractor-phone-arbitrator.service<br/>wifi_rpi_arbitrator_control_20261104.py<br/>Inherited wifi_primary_control_20261022.py<br/>Local Ethernet and TLS readiness; handheld starts Pause"]
    Phone --> URL["ntfy: local control ready with URL<br/>Poll network every 3 s; failed notice retry after 15 s<br/>Not a preflight PASS"]
    Producer --> Wait["tractor-startup-preflight.service<br/>tractor_preflight.py --startup: wait_for_readiness()<br/>Services, network, recorder and sensor readiness<br/>Poll every 3 s; default 300 s; overall unit timeout 600 s"]
    Recorder --> Wait
    Phone --> Wait
    Anchor --> Wait
    Wait -.-> Settling["Once services and network pass:<br/>ntfy startup sources settling"]
    Wait --> Starting["After readiness succeeds or times out:<br/>ntfy full preflight starting"]
    Starting --> Full["tractor_preflight.py: full checks even after readiness timeout<br/>5 s stable GNSS window; default wait 60 s<br/>RTCM, network, firmware, Pause, JRK, recorder, IMU and wheels<br/>Assisted position readiness when explicitly enabled"]
    Full --> Report["Daily report + best-effort ntfy PASS or FAILED<br/>3 attempts, 5 s HTTP timeout, 2 s between failures<br/>One-shot; no automatic motion or completed-failure rerun"]
    Boot --> Power["pilog.timer then pilog.service: pilog.sh<br/>About 30 s after boot, then every 2 min<br/>Daily 5 V, throttling, load, clock and temperature CSV"]
    Power --> Notice["Power ntfy: initial measured 5 V report<br/>Current notifier keeps pending report on network failure<br/>Retries on later samples; never gates capture or control"]
```

Script references: [producer](tractor_rpi/calc_publish_position.py),
[pose calculations](tractor_rpi/position_model.py),
[Heading startup](tractor_rpi/testing/configure_dual_f9p_5hz_profile_20260923.py),
[left USB recovery](tractor_rpi/tools/encoders/left_startup_20261130.py),
[bridge](tractor_rpi/teensy_serial_bridge_rpi_arbitrator_20261104.py),
[phone entry point](tractor_rpi/testing/webrtc/wifi_rpi_arbitrator_control_20261104.py),
[phone implementation](tractor_rpi/testing/webrtc/wifi_primary_control_20261022.py),
[recorder](tractor_rpi/telemetry_recorder.py),
[preflight](tractor_rpi/tractor_preflight.py),
[power logger](tractor_rpi/setup/pilog/pilog.sh).
Power-notifier retries describe the current repository script. Al reported
receiving its notice November 19; this does not claim a newly inspected installed
hash or a fresh offline-boot delivery test.

### Detailed startup sequence

These are the implemented paths, not a promise that every boot is healthy.
Engine OFF, tractor stationary, blades disengaged and handheld in Pause are the
startup procedure. The IMU does not infer engine-off from voltage or vibration.

1. **OS/device/network readiness:** udev supplies GNSS and tractor serial aliases;
   encoder discovery matches USB serial IDs, never ttyACM numbers. Ethernet must
   have `192.168.8.20/24`, gateway `192.168.8.1`; ZeroTier supplies the base route.
   `network-online.target` ordering alone does not prove those paths usable.
2. **Recorder starts independently after local filesystems.** It creates its Unix
   socket and daily storage without waiting for RTK, calibration or full preflight.
   Daily directories are Eastern dates, raw UTC/monotonic timestamps are retained.
   Segment names contain UTC time; rotate about every 15 minutes and at day change.
   Channels: `gnss`, `status`, `imu`, `encoders`, `pose`, `router`, `events` JSONL,
   plus `field.csv`, `metadata.json` and closed-segment `SHA256SUMS`. Low space/write
   failures report failure; no automatic deletion of evidence. Restart-on-failure
   delay is 3 s; producer restart-on-failure delay is 5 s.
3. **Position startup hook:** after network/recorder ordering, the F9P configuration
   script `testing/configure_dual_f9p_5hz_profile_20260923.py --heading-startup
   --device-wait-seconds 30` waits for devices, writes the established moving-base
   Heading profile to volatile RAM, requires ACK and independent 22-value readback,
   then releases the serial device. Failure prevents producer startup. This hook
   runs on every producer start attempt, not just once per boot. After it passes,
   the installed left-encoder hook runs as described above; then the producer
   starts. Left-hook health failure does not block GNSS acquisition.
4. **Bridge and phone:** bridge starts after network ordering, claims the Teensy
   using Pause, and requires matching fresh acknowledgement before Manual/Auto.
   The phone service requires the bridge alias, readable TLS files and the local
   Ethernet address. It starts control in Pause. Stopping the bridge can stop the
   dependent phone service; restarting only the bridge may not restore the phone.
   Both have 2 s restart-on-failure delays. A phone request is not actual output;
   local safety selection and the independent 500 ms Teensy lease remain active.
5. **Local-control ntfy notice:** phone connectivity monitoring checks every 3 s;
   when a private local address is available it attempts `Tractor01 local control
   ready` with the local URL (including its existing authentication handling).
   Failed notification attempts are retried at 15 s intervals. This notice means
   the local-control path is advertised, NOT that GNSS/calibration/preflight passed.
   The installed `--local-control-ntfy-only` suppresses ZeroTier-ready/delayed/recovery
   notices; those exist in the inherited monitor but are not expected here.
6. **Raw acquisition and calibration:** producer reader threads begin immediately;
   raw IMU is retained even while waiting. First producer start of a boot assumes
   the operator followed engine-off startup. A `/run/tractor-position/calibration-started`
   token survives service restarts and clears on reboot. Later producer restarts
   need an explicit engine-off preflight confirmation to arm fresh calibration.
   The producer requires fresh actual Pause, zero steering PWM, JRK requested and
   actual targets 2836, healthy Fixed stationary position with speed <=0.05 m/s,
   and both fresh valid quiet encoder streams continuously for **3 s**. Stationary
   encoder noise allowance is **32 ticks per 100 ms** (revised December 2 after
   Al confirmed stationary readings up to 24 ticks), scaled by device interval; raw
   ticks are unchanged. Then **1 s settling + 10 s calibration**, at least 800
   samples with gyro/acceleration noise and magnitude checks. A calibration failure
   disarms it; no silent moving-engine recalibration. Bias calibration is separate
   from compass alignment. Healthy position AND heading permit experimental
   heading anchoring every **5 s** by default; the field package explicitly
   selects each latest healthy native heading with source-time gyro alignment.
   With Phase 2 enabled, healthy GNSS heading can also anchor during position
   assistance. Opt-in navigation feeds the controller/supervisor; historical
   shadow output stays invalid for control. The four raw GNSS feeds are unchanged.
7. **Startup preflight readiness wait:** systemd orders the one-shot after network,
   producer, bridge, phone and recorder start jobs; overall service timeout is
   **600 s**. `wait_for_readiness()` checks recorder health, services, Heading-hook
   proof and network paths, then latest pose/calibration, heading-anchor existence,
   and nonzero GNSS/status/IMU/encoder recording counts. It polls with **3 s pauses**
   for a default **300 s**. Counts are not proof both encoders are currently fresh;
   the subsequent full checks test them separately. Once service/network checks
   pass it sends one `Tractor01 startup sources settling` notice. Timeout logs the
   missing-readiness condition and STILL proceeds to full checks; it is not a PASS.
8. **Full preflight and notice:** startup sends `Tractor01 full preflight starting`
   after the readiness wait returns, even if it timed out. Full checks require
   devices, RTCM flow, a stable **5 s** GPS/heading window (default wait **60 s**),
   status/JRK/firmware/Pause and recorder/IMU/both-wheel health. Heading satellite
   gate: >25 PASS, 24–25 WARNING (currently non-failing), <=23 fail. Requested and actual
   JRK neutral are 2836. Each encoder needs >=5 distinct device clocks in 5 s,
   latest age <=0.5 s and valid producer state; zero movement is allowed. The
   dated report is `/home/al/field_logs/YYYY-MM-DD/preflight_<local time>.txt`.
   Startup sends `Tractor01 preflight PASS` or `Tractor01 preflight FAILED` with
   the report location. Each preflight notice has up to **3 attempts**, **5 s**
   HTTP timeout per attempt, and **2 s** between failed attempts. Notification
   calls can extend elapsed startup time; delivery is never a health/motion gate.
9. **After completion:** startup is a one-shot (`RemainAfterExit=yes`), not a
   continuously reevaluated status. Its earlier failed state may remain after a
   later manual preflight passes. It does not automatically rerun after plugging
   a device back in. Pi power-monitor boot notices come from `pilog.sh`; reported repeated
   runtime alerts remain untraced. Inspect local reports/journals if ntfy is delayed.

Canonical stationary manual preflight (engine off, stopped, blades off, Pause):

```bash
cd /home/al/tractor2025 && sudo python3 -m tractor_rpi.tractor_preflight --expected-firmware teensy_main_20261110_rpi_command_lease_v5 --confirm-engine-off --heading-wait-seconds 120
```

`--confirm-engine-off` sends confirmation only after safe Pause/stationary checks
and waits **16 s** for a newly unarmed producer's stillness/settling/calibration;
it does not reset a valid existing bias. GPS wait is explicitly 120 s above,
not the 60 s default. Optional `--restart-gps-on-failure --confirm-engine-off`
permits one stopped recovery attempt and full recheck; default boot does not
restart GPS in a loop. Never select Auto on FAIL; PASS is not motion permission.

### Pi power and CPU resource logging

Located on Tractor01 November 19: `pilog.service` runs `/usr/local/bin/pilog.sh`
as root, Nice15, timeout120s. Timer starts about30s after boot and every2min
thereafter, accuracy10s. CSV fields are `time,uptime_s,ext5v_v,throttled,load1,
load5,arm_mhz,temp_c`; `vcgencmd` supplies Pi5V/throttling/clock/temperature and
`/proc` supplies uptime/load. Load is not CPU utilization percent. The first
sample creates a boot power ntfy report including the measured 5 V bus voltage,
throttling flags, load, clock and temperature; `/run/pilog.current` tracks its CSV. This
script does not contain the reported repeated runtime alert logic.

Notification reliability fix prepared November 19 (not installed yet): separate
RAM files `/run/pilog.current.notice-pending` and `.notice-sent` retain the initial
report and delivery state. One attempt per two-minute sample, connect timeout5s,
total timeout10s. Only HTTP2xx acceptance creates the sent marker; network/HTTP
failure stays pending and is retried on later samples, including after midnight.
CSV capture continues and journal records pending/accepted status. Payload keeps
its original measured sample time; delayed acceptance is not phone delivery proof.
An upgrade from the old script has no previous delivery marker, so its first
invocation queues one catch-up power report labelled with its actual sample time.
Activate via `sudo python3 tractor_rpi/setup/pilog/migrate_pilog.py --update-notifier`
after reviewed source synchronization; no control service restart is involved.

Installed November 19 storage-only replacement: `tractor_rpi/setup/pilog/pilog.sh`, with original
capture, README and isolated checks alongside it. Output is
`/home/al/field_logs/YYYY-MM-DD/pilog_YYYY-MM-DD_HHMMSS.csv`, Eastern date/time,
next to telemetry segments. It handles midnight and midboot migration without
repeating boot notices; historical logs remain untouched. **Installed and sample verified November 19 at 13:00 EST.**
Do not append power samples inside sealed/checksummed telemetry segments. The
frozen collector still defaults to `/var/log/pilog`; new daily files need explicit
collection paths. Legacy archive and all 33 file hashes were independently verified on Windows; privileged removal is pending the operator cleanup command.

### Mission compatibility boundary

#### Current operator mission-start sequence — December 1, 2026

Use this sequence for the IMU-assisted boundary test. Al explicitly requires
dashboard and voice guidance before driving to the start, and physical
transmission disengagement while starting/checking the mission controller.

1. Engine OFF, stopped, blades OFF, handheld PAUSE: current startup hooks and
   `enable --boundary-auto --stationary-engine-off-pause` must finish with the
   final canonical preflight PASS. Calibration and both encoders must pass.
2. Start engine, blades remain OFF. Start the current boundary dashboard in a
   dedicated PuTTY window with
   `python3 -m tractor_rpi.tools.phase1_heading.field_test_20261125 dashboard --boundary-auto`.
   Keep the window open; open its keyed URL (local LAN preferred) and click
   **START VOICE GUIDANCE**. Voice is browser speech from this dashboard, not
   the NAS voice-note proof of concept or a separate control service.
3. Inspect the start/route, then use handheld MANUAL with transmission engaged
   to reach the known start using the dashboard/voice guidance. Stop securely,
   return handheld to PAUSE, then physically disengage the transmission using
   the established mechanical release procedure. Only operate the release
   while stopped. Physical disengagement differs from JRK neutral or software
   Pause and is not sensed/verified by the dashboard.
4. Click **Start Mission** in the current boundary dashboard and accept its
   confirmation. This starts the current proposal-only Pure Pursuit controller
   in PAUSE, performs fresh preflight without restarting calibration/services,
   and records the pursuit CSV/transcript in the dated folder. It does not
   select AUTO. Do not additionally run a second controller in another PuTTY.
5. Keep transmission disengaged and handheld PAUSE until the dashboard reports
   **READY FOR GUARDED AUTO**, with fresh controller/status, preflight PASS and
   healthy control path. Before controller startup, no controller telemetry is
   expected; after startup its absence is a fault to resolve.
6. While still stopped in handheld PAUSE, physically engage the transmission,
   ensure the route ahead is clear, then select **AUTO on the handheld**. Start
   Mission and AUTO are separate operations. If any check fails, stay in Pause;
   do not engage for Auto or force progress by cycling Auto.
7. Mission uses confirmed RTK position, healthy GNSS heading or <5 s IMU heading
   assistance capped at0.5m/s. Observe route CTE, actual steering and status.
   Voice guides/informs; it never grants or restores motion authority.

The dashboard adapter is
`tractor_rpi/tools/phase1_heading/boundary_dashboard_20261201.py`, loaded by the
existing field tool. It reuses existing dashboard/voice and authenticated Start
handling, launches the current boundary starter and uses the continuous boot
recorder. It does NOT call the old private-logger launcher. Existing frozen
production/review dashboards are historical for this test. Closing this current
dashboard stops its child controller; keep both handheld and window available.
Pause readiness includes a read-only geometry/zero-proposal health feed. When
the supported-pose controller is otherwise ready and waiting only for operator
Pause to change, the safety transport reports an active controller process with
zero speed/steer; dashboard state remains WAITING. It cannot promote a positive
proposal or select Auto. This prevents startup health from depending on prior
Auto motion. Existing bridge service/authority is unchanged.
Desktop tests are not field commissioning. Blades remain OFF throughout.

The frozen November 4 launcher/controller/dashboard package is retained for
provenance. Its launcher starts a private logger and uses an old UDP-binding
preflight, so **do not run it unchanged with the boot recorder**. A reviewed
successor must query canonical preflight and export recorder segments instead.
The controller still consumes raw GNSS on 6010 and proposes commands on 6015;
no IMU/encoder-supported pose has been connected to it. The old
`field_test_logger_20260828.py`, standalone IMU logger and old dated preflight
must not compete with the boot recorder for UDP 6009.

### Prepared but not installed

[`battery_voltage_logger_20261111.py`](tractor_rpi/testing/battery_voltage/battery_voltage_logger_20261111.py)
and [`tractor-battery-logger.service`](tractor_rpi/setup/tractor-battery-logger.service)
are a **DRAFT - UNTESTED IN THE FIELD** candidate for independent 10-second
JRK VIN logging. They were not installed before Tractor01 shut down on
2026-11-11. Do not describe them as a running service until installation and a
stationary validation are explicitly approved and completed.

---

## RPi–Teensy Safety Boundary and Data Flow

### What replaced the retired Teensy bridge

The running replacement is
[`teensy_serial_bridge_rpi_arbitrator_20261104.py`](tractor_rpi/teensy_serial_bridge_rpi_arbitrator_20261104.py),
started by `tractor-teensy-bridge.service` (alias `tractor-rpi-arbitrator.service`). It combines two roles in one
process:

1. **Bidirectional Teensy bridge:** exclusively owns `/dev/teensy` at 460800
   baud, parses Teensy `STEER`, `TRANS`, `RPI_CTL`, and `SYS` rows, and
   republishes the combined status on UDP 6003.
2. **RPi safety arbitrator:** receives authenticated phone intent on UDP 6014
   and the Pure Pursuit proposal/health feed on UDP 6015, joins those with
   returned Teensy health, chooses the one allowed output, and sends it to the
   Teensy.

The implementation deliberately inherits proven parsing and telemetry code
through this chain:

`teensy_serial_bridge_rpi_arbitrator_20261104.py` →
`teensy_serial_bridge_rpi_arbitrator_motor_off_20261031.py` →
`teensy_serial_bridge_rpi_lease_pause_20261031.py` →
`teensy_serial_bridge_20261002.py` →
`teensy_serial_bridge_20260728.py`.

This inheritance does **not** mean the old `teensy-bridge.service` is running.
The 20260728 file is retained as a parser/UDP compatibility base inside the
new process. The production service conflicts with the old service so exactly
one process owns the serial device.

### Actual RPi-to-Teensy command

The RPi sends one CRC-protected ASCII command type:

```text
RPICMD,<session>,<sequence>,<mode>,<drive>,<steering>*<CRC16>\n
```

It contains only:

- a random RPi session ID and monotonically advancing uint32 sequence;
- mode: Pause, Manual-percent, Auto-m/s, software E-stop, or reset-Pause;
- drive: signed percent in Manual, calibrated m/s in Auto, otherwise zero;
- normalized steering from `-1.0` right through `+1.0` left; and
- CRC-16/CCITT-FALSE integrity protection.

The frame does **not** contain a wall-clock timestamp, a selectable lease
duration, the supervisor state, or the textual stop reason. The Teensy measures
freshness from local arrival time with its fixed 500 ms lease. The full joined
state and exact reason remain RPi diagnostics in the UDP 6003
`rpi_arbitrator` object.

A newly started RPi session must first claim the Teensy with Pause (or may send
E-stop). The RPi adapter blocks Manual/Auto until matching `RPI_CTL` telemetry
acknowledges that Pause session and sequence as fresh and usable. Motion frames
are normally sent at 10 Hz. Pause/E-stop/reset-Pause frames are retried every
250 ms while required.

### RPi supervisor responsibilities and Pause triggers

The RPi owns mission-level interpretation. It validates and joins phone,
navigation, route, and returned low-level health before it decides which
generic command the Teensy may receive.

The current RPi supervisor selects or latches Pause for:

- operator Pause; invalid/non-finite input; an input sequence fault; or an RPi
  command-scheduler gap greater than 250 ms;
- stale Teensy status, an unhealthy Teensy lease/watchdog, a latched steering
  fault, invalid JRK diagnostics, or active JRK halting errors;
- Manual phone intent older than 500 ms or Manual drive/steering outside the
  permitted ranges;
- Auto requested while the mission controller is not `RUNNING`;
- Pure Pursuit command or health telemetry older than 500 ms;
- GPS age over 1.0 second, RTK quality below `RTK Fixed`, invalid heading,
  heading carrier not fixed, or heading accuracy worse than 1.0 degree;
- a mission route hash mismatch/missing route, the encoded 2.0 m route-corridor
  check failing, or an Auto speed outside `0..1.8 m/s`; and
- any other joined local-health failure.

Phone freshness is the one deliberately bounded exception in an already
running Auto mission. When the production package explicitly preauthorizes
`COMMUNICATIONS_DEGRADED`, a stale phone link may continue for less than five
seconds with no distance limit while **all** local health checks remain good.
Manual does not use the exception. Five healthy seconds clear an unexpired
incident; brief reconnects retain its origin. Latched stops require stopped
Pause acknowledgement. See December 3 policy above.

The phone E-stop request always wins. It makes the RPi send the zero-output
E-stop mode, which latches the Teensy software E-stop and grounds the engine
stop circuit through the Teensy relay. Reset-Pause can clear that software
latch only while retaining zero output; it never grants motion.

### Teensy responsibilities and independent local triggers

The Teensy is the deterministic low-level controller. It does not interpret
GPS, RTK, heading, route geometry, phone timing, or Pure Pursuit state. It:

- accepts only the `RPICMD` schema; verifies CRC, field count, finite/range
  limits, session claim, and forward sequence order;
- rejects a new session that begins with Manual/Auto, duplicate or old
  sequences, malformed frames, unsupported legacy commands, and out-of-range
  commands;
- measures command age locally and, if no valid command arrives within 500 ms,
  latches lease expiry, commands JRK neutral, and applies Pause steering
  behavior until a fresh Pause re-arms the lease;
- maps the already-authorized drive/steering values to the JRK transmission
  target and steering PID;
- owns the steering-response watchdog: when PID output is at least 150 PWM,
  absolute steering error is at least 25 pot counts, and commanded motion does
  not move the pot at least 5 counts in the correct direction within 750 ms,
  it latches a steering fault, removes steering drive, and immediately commands
  transmission neutral;
- polls and reports JRK target/feedback, validity, errors, voltage, and current;
  the RPi currently uses diagnostic validity and halting errors as joined Pause
  triggers; and
- owns the software E-stop relay state and publishes low-level status back to
  the RPi.

The large red tractor E-stop and rear mechanical transmission release are
independent hardware barriers outside this software protocol. In current
production code, the compatibility field named `physical_pause_released` is
derived from the authenticated phone mode because the old NRF mode switch is
retired; it is not evidence of a separate physical Pause input read by the
Teensy.

---

## Latest Tools for Developing Missions

Use the most recent applicable workflow, but do not select a script merely
because its filename has the newest date. Mission builders are often frozen to
one site, source dataset, route, or approval checkpoint.

### Current coverage-planning workflow

The current reusable workflow starts with traceable source-data approval, not
with waypoint generation:

1. Read the [coverage-planning handoff](field_testing/sites/62_Collins_multi_boundary_20260915/planning/20261020_coverage_planning_handoff/README.md)
   and its linked lineage/approval requirements.
2. Use the [Coverage Dataset Verifier](field_testing/tools/coverage_dataset_verifier/README.md)
   to inspect source evidence and record source decisions. Its append-only
   SHA-256 approval ledger is the first gate; it does not create a mission.
3. Use [`build_62_collins_staged_coverage_20261019.py`](field_testing/tools/build_62_collins_staged_coverage_20261019.py)
   only for the implemented Stage 0 reconciliation. Later cells, stripes,
   turns, waypoint generation, and launch integration remain blocked until the
   preceding owner-review gates are complete.
4. Use [`MULTI_BOUNDARY_TO_WEB_MISSION_WORKFLOW.md`](field_testing/MULTI_BOUNDARY_TO_WEB_MISSION_WORKFLOW.md)
   and [`SITE_COVERAGE_MISSION_WORKFLOW_20260724.md`](tractor_rpi/pure-pursuit/mission_planning/SITE_COVERAGE_MISSION_WORKFLOW_20260724.md)
   as process/reference guides. Their older example commands and runtime names
   must be reconciled with the current production stack before use.

For 62 Collins, the [site inventory](field_testing/sites/62_Collins_multi_boundary_20260915/site_inventory/README.md)
is the geometry/lineage starting point. Preserve raw captures, extracted
segments, inventory revisions, and approval records; never hand-edit a final
mission in a way that breaks regeneration or provenance.

### Building and reviewing a specific mission package

- Put each mission in a self-contained `mission_plans/<dated_name>/` package
  with the builder, generated waypoint file, matching waypoint-audit CSV,
  machine-readable validation/report, review visualization, verifier,
  launcher, dashboard integration, README, and pinned hashes.
- Use the builders under [`field_testing/tools/`](field_testing/tools/) and the
  prior site packages as reviewed implementations, not as generic inputs. For
  example, [`build_62_collins_consolidated_perimeter_mission_20260929.py`](field_testing/tools/build_62_collins_consolidated_perimeter_mission_20260929.py)
  is specific to that consolidated-perimeter package.
- Keep generated candidates labeled **REVIEW ONLY** or
  **DRAFT - UNTESTED IN THE FIELD** until the route image, geometry, audit,
  limitations, verifier, and exact launch package receive the required
  approvals. Building a route never authorizes field motion.
- The currently exercised outer-perimeter runtime is the frozen
  [2026-11-04 phone-arbitrator package](field_testing/sites/62_Collins_multi_boundary_20260915/mission_plans/20261104_PHONE_ARBITRATOR_OUTER_PERIMETER_DRAFT_UNTESTED/README.md).
  Do not silently substitute a new route or controller into that package.

---

## Tools for Gathering End-of-Mission Telemetry

Current manual acquisition uses the boot recorder described above, not a separate
mission logger. The older evidence table below describes frozen mission sources;
do not start those competing loggers on the consolidated runtime. Preserve phone
and Pi journals in addition to sensor segments where available.

The logger and runtime producers are part of the evidence chain:

| Evidence | Producer / normal location | What it establishes |
|---|---|---|
| Synchronized mission CSV | [`field_test_logger_20260828.py`](tractor_rpi/field_test_logger_20260828.py), mission-specific directory under `/home/al/field_logs/` | UDP 6003 controller/Teensy/JRK state plus UDP 6009 GPS/heading state, including JRK VIN telemetry |
| Pure Pursuit CSV | Current controller, normally `/home/al/repos/field-testing-data/pursuit_log_*.csv` | Route index, pose, target, tracking, GPS/heading health, proposal, and controller decisions |
| Authoritative phone/server JSONL | `tractor-phone-arbitrator.service`, under its configured `/home/al/field_logs/` directory | Accepted phone requests, mode/session changes, and server-side timing |
| Phone flight-recorder JSONL | Uploaded by the phone-control page beside the server log | Client-observed scheduler, request, acknowledgement, timeout, and network events; diagnostic rather than motion authority |
| Pi power/resource CSV | Installed `pilog.timer`, `/usr/local/bin/pilog.sh`, daily `/home/al/field_logs/YYYY-MM-DD/` | 5 V input, throttling flags, load averages, ARM frequency and temperature; not CPU utilization percent or 12 V battery voltage |
| Runtime snapshot | `/run/tractor-phone-control/diagnostics.json` | Latest phone-arbitrator diagnostics at collection time |
| Service/network/repository state | `systemctl`, `journalctl`, `ip`, `zerotier-cli`, and Git read-only commands | Exact processes, current-boot events, network paths, commit, and working-tree state |

After a mission, keep the tractor stopped, engine off, blades disengaged, and
handheld in Pause. Stop the foreground dashboard/controller normally, then
copy evidence without modifying the source logs. Record the mission start time
and exact file paths before using time-based searches.

[`collect_tractor01_run_evidence_20261114.py`](field_testing/tools/collect_tractor01_run_evidence_20261114.py)
is the prepared current collector. It consumes a JSON run manifest containing
the exact field CSV, Pure Pursuit CSV, dashboard transcript, route, audit,
start time, firmware identity, and repository path. It targets the current
production services, includes applicable `/var/log/pilog` evidence, verifies
an internal manifest, and creates and verifies a `.tgz` plus `.tgz.sha256`.
The outer-perimeter launcher is wired to call it after stopping its logger.
This path is being synchronized to Tractor01 with the 2026-11-16 revision but
remains **UNVALIDATED ON TRACTOR01**. Do not describe automatic collection as
validated until it passes a separately approved stationary RPi validation.

The historical
[`collect_master_manual_phone_run_20261006.sh`](field_testing/sites/62_Collins_multi_boundary_20260915/mission_plans/20261006_master_manual_phone_rerun_field_test/collect_master_manual_phone_run_20261006.sh)
remains useful for lineage, but it has old mission paths and retired service
names and must not be run unchanged.

Every completed collection must contain, when available:

- mission, pursuit, phone-server, phone-flight-recorder, recovery, and Pi logs;
- dashboard/controller diagnostics, current-boot service journals and status,
  network state, repository SHA/status, collection metadata, and the exact
  mission/audit files or their hashes;
- a relative-path SHA-256 manifest created after collection; and
- a `.tgz` archive plus a separate SHA-256 file, both copied off Tractor01 and
  independently verified before any cleanup.

Never delete or truncate the original Tractor01 evidence merely because an
archive was created. Cleanup requires a verified second copy and explicit
scope. The independent battery logger is not yet a source until its prepared
but uninstalled status above changes through field validation.

---

## Tools for Analyzing End-of-Mission Telemetry

For the next GPS/IMU/encoder integration chat, read the
[two-square encoder calibration record](obsidian_vault/02-testing/20261120-two-square-encoder-calibration.md)
alongside `obsidian_vault/02-testing/20261120-pose-fusion-context.md`.
The calibration record supersedes the older context/continuation prompt's
"first calculate ticks/metre" task: Al's eight selected November 19 sections
have now been fitted, giving **left 11324.463159335863 ticks/m** and
**right 11303.42226070444 ticks/m**. Use these working empirical values for
the next offline pose work; keep 16384 ticks per magnet revolution unchanged.
The record preserves the actual two-square run, exact EST time slices, raw
archive/session identity, method, validation, derived files and future tire-change
recalibration trail. It distinguishes this all-eight fit from the earlier shorter
strict-screen fit. Calibration is not installed/commissioned; current pose remains
shadow-only and invalid for control. Next work is wheel/gyro pose prediction and
actual-loss/healthy-mask replay, not repeating the completed scale analysis.
The broader context includes implemented/proposed function-level Mermaid diagrams;
its companion `20261120-pose-fusion-continuation-prompt.md` is historical where it
still requests the now-completed initial calibration.


Use preserved copies for analysis and keep generated results separate from raw
evidence. For the new segmented November 19 recorder format use
`field_testing/tools/build_tractor01_sensor_replay_20261119.py`,
`tractor-sensor-replay-template.html` and
`check_sensor_replay_ui_20261119.cjs`. Derived package:
`field_testing/sites/62_Collins_multi_boundary_20260915/analysis/20261119_manual_sensor_replay/`.
It reuses the November 17 IMU replay/shared mission geometry and adds both wheels,
recorded steering/manual drive and JRK VIN. It verifies segment checksums/counts,
uses preceding source samples only, and labels wheel scales provisional.
The November 17 builder expects standalone CSV capture; do not feed it new JSONL
segments unchanged. See the dated session summary and next-step handoff:
`obsidian_vault/02-testing/20261119-startup-sensor-integration-accomplishments.md` and
`obsidian_vault/02-testing/20261119-pose-integration-next-step-handoff.md`.

For the frozen outer-perimeter format, the preferred replay tool is
[`build_tractor01_mission_replay_20261109.py`](field_testing/tools/build_tractor01_mission_replay_20261109.py).
Pass explicit `--evidence-root`, mission CSV, pursuit CSV, phone JSONL, mission
path, audit path, run ID, and output directory for a new run; do not rely on its
November 9 defaults. It produces:

- a self-contained historical replay HTML;
- `REPORT.md` with source filenames and SHA-256 hashes;
- `safety_pause_timeline.csv`, grouping complete motion interruptions;
- `pause_transition_details.csv`, retaining individual low-level Pause
  transitions; and
- `safety_condition_loss_episodes.csv`, measuring each continuous raw RTK,
  heading, GPS-feed, or corridor threshold breach and its duration.

The [November 11 analysis README](field_testing/sites/62_Collins_multi_boundary_20260915/analysis/20261111_phone_outer_perimeter_replay/README.md)
is the current example of these outputs and explains their different duration
semantics. Replay sample numbers and route waypoint numbers are not the same.
Overlapping condition-loss episodes must not be summed as independent stopped
time.

### Standard post-mission replay and analysis

Use [tractor-sensor-replay-template-20261214.html](field_testing/tools/tractor-sensor-replay-template-20261214.html)
for new post-mission replays. It preserves the December 2 sensor layout and
adds left-button drag panning. Reuse the shared sensor replay builder and
adapt its inputs to the actual run's logs. The dated December 2 builder is
the reference for the sensor and navigation overlays. Generate self-contained
HTML with the archived mission path, actual GNSS track, recorded sensor
charts, searchable operator actions and safety stops, and source SHA-256
hashes. Only show an assisted position or heading as used for control when
the run logged that source. Verify the daily archive and segment manifests,
and test map panning, zoom, playback and event jumps offline.

Copy this prompt for a new field day:

> Analyze the Tractor01 field day for YYYY-MM-DD using the verified archive,
> its SHA-256 sidecar, and the exact mission copy in the run evidence.
> Build the standard offline post-mission replay defined in AGENTS.md. Include
> the mission overlay, recorded AUTO, PAUSE and MANUAL modes, and searchable
> safety stops, handheld actions and actual AUTO resumptions. Summarize each
> degradation that interrupted AUTO in the table below. Use timestamped
> controller or sensor evidence for A and B, and bridge output for D. For
> intermittent recovery, give the first good reading separately if useful.
> B is the first good reading after the last failure in that incident before
> recovery. C is B minus A without adding the configured stability wait.
> Mark unavailable recoveries with the end of observed evidence. Count blocked
> AUTO requests separately. Report the likely handheld wording and the source
> of that inference. Identify source files and hashes and label any gaps.
>
> | First failed check | A · Degradation began | B · Sensors recovered | C · Duration | D · Actual AUTO resumed |
> | --- | ---: | ---: | ---: | ---: |

Shared replay support lives in
[`build_tractor_mission_replays_20260919.py`](field_testing/tools/build_tractor_mission_replays_20260919.py),
[`build_tractor01_mission_replay_20260923.py`](field_testing/tools/build_tractor01_mission_replay_20260923.py),
and [`tractor-mission-replay-template.html`](field_testing/tools/tractor-mission-replay-template.html).
Use focused analyzers only for the dataset named in the script/documentation;
older dated analyzers are preserved for reproducibility, not automatically the
best tool for a new run.

[`build_rtk_slow_crawl_counterfactual_20261110.py`](field_testing/tools/build_rtk_slow_crawl_counterfactual_20261110.py)
is a bounded historical what-if tool, not a reconstruction, controller change,
or motion authorization. Counterfactual outputs and any policy inferred from
them remain **DRAFT - UNTESTED IN THE FIELD** until separately implemented,
reviewed, and field validated.

---

## Durable Operational and Evidence Rules

### Field-command discipline

- PuTTY normally opens in `/home/al`, not the repository. Start commands with
  `cd /home/al/tractor2025` or use an absolute repository path.
- Before field work, confirm `main`, a clean tree, the exact expected commit,
  the exact firmware identity, and the installed service commands.
- Keep source/build approval, service installation, firmware flashing,
  stationary commissioning, engine-on movement, and blade operation as
  separate approvals. Never infer a later approval from an earlier one.
- Do not restart a healthy service merely to rediscover a fact already proven
  for the current boot. Use current-boot journals and the canonical preflight.
- Distinguish `Phone request` from `Actual output`. The RPi supervisor or
  Teensy may correctly hold Pause even when the phone requests Manual or Auto.
- A review dashboard intentionally reports no controller telemetry because it
  cannot start the controller. Do not diagnose those expected labels as a
  fault without checking live bridge/GPS state.

### October 29 phone-network investigation lessons

- Server acceptance records are authoritative for commands and session state.
  Phone logs can contain retried duplicate event batches.
- Never estimate phone-to-server one-way latency by subtracting unsynchronized
  wall clocks. Use RTT or a measured clock-offset exchange; safety freshness is
  based on local monotonic arrival time.
- Historical `send_queued` counted 200 ms timer collisions while one HTTPS
  request was in flight; it was not OS packet-queue depth. With median RTT near
  the send period, collisions were expected.
- Historical unexplained aborts were the page's 1,000 ms application timeout.
  HTTP 409 responses were usually consequences of session invalidation and
  recovery races, not the initiating transport fault.
- Direct GL-router phone control materially outperformed the former ZeroTier
  heartbeat path in stationary tests. Use the local Ethernet/router path for
  real-time phone authority and ZeroTier for dashboard, maintenance, RTK-base
  access, and log transfer.
- Keep the 500 ms phone/Pure-Pursuit/Teensy freshness and command-lease limits
  independent from any longer degraded-mode policy. Do not implement degraded
  behavior by extending a watchdog.
- A bounded degraded incident begins at the first loss. Reconnects cannot reset
  its time origin. Five healthy seconds clear an unexpired phone incident;
  latched stops require stopped-Pause acknowledgement. Missing health fails closed.
- ntfy is best-effort information only. Server acknowledgement does not prove
  timely phone delivery, and a notification must never grant, reset, or extend
  motion authority.
- Diagnose communications by measured layer: phone scheduler, phone/router
  link, server processing, ZeroTier direct/relay state, Pi scheduling,
  Pi-to-Teensy status, and Pure Pursuit freshness. Do not attribute a fault to
  an unmeasured layer.

### Evidence handling

- **Before every field shutdown**, follow
  [`field_testing/FIELD_SHUTDOWN_EVIDENCE_CHECKLIST.md`](field_testing/FIELD_SHUTDOWN_EVIDENCE_CHECKLIST.md).
  Phone-server command logs (`wifi_primary_control_*.jsonl`) AND client flight
  recorder logs (`phone_flight_recorder_*.jsonl`) are mandatory run evidence.
  Copy the relevant files into `/home/al/field_logs/YYYY-MM-DD/phone_logs/`,
  include them in the daily export, and verify an off-Tractor01 copy before
  shutdown. The default source is `/home/al/field_logs`, outside dated folders;
  inspect the installed phone service's `--log-dir` rather than assuming it.
  Include sessions opened before midnight when they overlap the run. Do not
  assume sealing telemetry collects these separate logs. Preserve originals;
  an active-file copy is a timestamped snapshot, not a closed complete log.

- Preserve raw files and SHA-256 manifests before analysis. Derived replays and
  CSVs must identify their source files and hashes.
- Grouped motion interruptions and raw threshold-breach episodes are different
  measurements. Do not sum overlapping condition durations as if they were
  independent stopped time.
- Mark counterfactual replays and proposed controller policies
  **DRAFT - UNTESTED IN THE FIELD**. A replay is not field validation.
- The current durable live-state reference is
  [`field_testing/TRACTOR01_CURRENT_FIELD_CONTEXT.md`](field_testing/TRACTOR01_CURRENT_FIELD_CONTEXT.md).

---

## Repo Structure
```
tractor2025/
├── AGENTS.md                     ← this file
├── README.md
├── markdown_cross_reference.csv
├── obsidian_vault/               ← Obsidian engineering notebook (open as vault)
│   ├── 00-project-overview.md   ← hardware ref, key files, RPi connection
│   ├── 01-plan/milestones.md    ← project milestones
│   ├── 02-testing/              ← dated session logs (YYYYMMDD-topic.md)
│   ├── 03-design/               ← component notes, wiring, CAD prompts
│   ├── 04-reference/            ← laptop setup, git workflow, PDFs
│   ├── 05-future-ideas/         ← deferred work (IBT-2 Gen2, etc.)
│   └── attachments/             ← all images
├── tractor_teensy/              ← Teensy 4.1 firmware (PlatformIO)
│   ├── platformio.ini             ← canonical software build configuration
│   └── src/teensy_main_20261110.cpp
├── radiocontrol_nrf24radio/     ← Retired handheld NRF firmware retained as history
├── tractor_rpi/                 ← RPi 5 scripts and testing utilities
│   ├── f9p/                     ← dual F9P RTK scripts
│   ├── light-tower/             ← LED tower control
│   ├── oak-camera/              ← OAK-D WebRTC teleoperation
│   ├── pure-pursuit/            ← path following algorithm
│   ├── servo-board/             ← PCA9685 servo board scripts
│   ├── setup/                   ← RPi setup and install scripts
│   ├── teensy/                  ← Teensy serial bridge scripts
│   ├── testing/                 ← test sketches and scripts
│   └── webrtc/                  ← WebRTC streaming
└── BridgevilleRTKBase/          ← RTK base station (Bridgeville PA)
```

---

## Development Machines

The permanent Windows checkout used in the 2026-11-11 cleanup and replay work
is `C:\Repos\tractor2025`. RPi5NAS is also a development/NAS machine. Always
check the actual current working directory and synchronize through GitHub
`main`; do not assume one checkout already contains another checkout's work.

### RPi5NAS

- Hostname: `RPi5NAS` | User: `al`
- Hardware: Raspberry Pi 5 Model B Rev 1.0 (aarch64)
- OS: Ubuntu 25.04 (Plucky Puffin), kernel `6.14.0-raspi`
- Local IPs: `192.168.1.2`, `192.168.1.205` | ZeroTier IP: `192.168.193.217`
- Also runs as a NAS: 2× 1.8 TB NVMe (`nvme0n1`, `nvme1n1`, Crucial P3) + Docker.
- Repo lives on the SD card root (`/dev/mmcblk0p2`, `/`), not the NVMe pool.
- Role: development, evidence storage, and NAS services. Tractor01 pulls and
  runs reviewed GitHub revisions.
