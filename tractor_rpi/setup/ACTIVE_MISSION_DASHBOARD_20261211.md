# Tractor01 active mission dashboard — December 11, 2026

Prepared in the development checkout. Raspberry Pi deployment and parked
validation are pending. This workflow uses standard GNSS and the existing
five-second phone-loss policy. The earlier assisted-position launcher is archived.
For the next North test and Post Mission page, use the
[December 14 setup](NORTH_POST_MISSION_20261214.md).

## Operator workflow

1. Push reviewed mission TXT files directly under `missions/active/`.
2. Power up Tractor01 while parked. Open the ZeroTier dashboard link from ntfy or
   read `/run/tractor-mission-dashboard/dashboard-url.txt` on the Pi. Treat the link
   as an operator credential. A sync failure still allows the Startup page.
3. Open **Startup**. Check sync status and select **Run Preflight** after confirming
   engine off, blades off and handheld Pause. A failed sync blocks Start Mission.
   If you repair Git over SSH, rerun `repo-sync.service`, reload the dashboard and
   run preflight again for the synced commit. The dashboard records the result of
   the canonical check it starts. A dashboard service restart requires a new check.
4. Review the route shown for the selected mission, then select **Start Mission**.
   Start the controller while stationary, with blades off, handheld Pause and the
   transmission mechanically disengaged. After readiness, engage the transmission
   while still in Pause, then select handheld AUTO. The dashboard cannot sense the
   mechanical release. End the mission with **End Mission**.

Each run folder in the daily field logs includes the original previewed mission
TXT, its Git commit, the pursuit CSV and controller transcript. The RPi arbitrator
accepts proposals for the current dashboard run and expires them when the run
ends. A Git hash is unnecessary for identifying the active run on the bridge.

## One-time deployment and rollback

On the Pi, compare installed units and overrides with the reviewed checkout while
parked, engine off, blades off and handheld Pause. Preserve installed units and
the previous `/usr/local/bin` sync helper in a backup. Check
`field_testing/TRACTOR01_CURRENT_FIELD_CONTEXT.md` before live work.

After the reviewed commit is published and pulled, install the sync changes with
`bash tractor_rpi/setup/install_repo_sync.sh` from `/home/al/tractor2025`. Install
`tractor-mission-dashboard.service` and the revised `tractor-teensy-bridge.service`
from `tractor_rpi/setup/` into `/etc/systemd/system/`. Reload systemd and enable
the dashboard unit. Disable `tractor-startup-preflight.service` if enabled so the
manual dashboard check is the normal operator workflow. Review persistent bridge
and producer overrides for the old assisted-pose test before rebooting. Confirm
the URL, Startup sync result, manual preflight, and fresh phone Pause before
starting the first controller. The reboot clears the old boot-only overrides.

For rollback, disable the new dashboard unit, restore the saved repo-sync and
bridge installations and preflight enablement, reload systemd and reboot while
parked. Check the restored checkout and bridge configuration before field use.

## Archive provenance

| Former path | Archive path | Original SHA-256 |
|---|---|---|
| `setup/install_repo_sync.sh` | `archive/install_repo_sync_pre_20261211.sh` | `d7864911524babeff37f621bd865961fdd77b3486cda8b3ec7c25d5f058b6e3c` |
| `setup/repo_sync_check.sh` | `archive/repo_sync_check_pre_20261211.sh` | `d460dc8b710c84ae27581732114c85b0fc36ca19ec381936f0c74513c3e9b27b` |
| `tools/phase1_heading/field_test_20261125.py` | `archive/phase1_heading/field_test_20261125.py` | `e802c772354df21a1c7f2d8c7b20eac03a72319e12c3fb8165f511f9862be07e` |
| `tools/phase1_heading/boundary_dashboard_20261201.py` | `archive/phase1_heading/boundary_dashboard_20261201.py` | `40458e974cfe4fba629c36224369153593afa465e8a2ffa893e5cf99ed4206e1` |

Paths are relative to `tractor_rpi/`. The two Python files have updated imports
for the archive location. The September dashboard rendering code and November
bridge code are still shared runtime dependencies of the dated December 11
entry points.
