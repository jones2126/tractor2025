# December 14 North mission and post-mission collection

Deploy while stationary, engine off, blades off and handheld Pause. From a
Tractor01 checkout containing the reviewed changes, run:

```bash
cd /home/al/tractor2025
git pull --ff-only origin main
bash tractor_rpi/setup/install_north_post_mission_20261214.sh
sudo reboot
```

The installer adds narrow service overrides for the reviewed encoder
calibration and the supported pose feed, plus two post-mission systemd units
and permission for the dashboard account to start those units. It leaves the
existing position service overrides, including the left encoder startup hook,
in place. Boot sync alone does not install systemd overrides.

On the dashboard, run Startup preflight with the engine off. Check that
**Assisted position readiness**, **IMU calibration and heading alignment** and
both encoder checks pass. The North start confirmation states that both
assistance sources are enabled. Start Mission also checks for fresh confirmed
GNSS and the exact reviewed encoder calibration before arming the controller.
The installer enables `TRACTOR_POSITION_HEADING_HANDOFF=1` in both the pose
producer and dashboard bridge service. Rerun the installer after pulling the
handoff update, even if the post-mission buttons are already installed.
Other active missions continue to use standard GNSS. To check the installed
setting after reboot:

```bash
systemctl show calc-publish-position.service tractor-teensy-bridge.service -p Environment
```

North uses F9P heading while healthy and starts an IMU-only window when
heading degrades. At five seconds, AUTO can use a fresh position bearing if
position remains RTK Fixed, the nominal 0.4 s window spans at least 0.10 m,
and signed calibrated wheel travel confirms at least 0.10 m/s forward over
that same window. The assisted speed cap remains 0.5 m/s. If any condition
fails at or after the deadline, wait in Pause for F9P heading recovery and
follow the normal resume checks. Encoder-assisted position still has the
existing five-second allowance. Parked and field validation are required.

The recorded pose stream carries `navigation.heading_source`, the parallel
IMU-only estimate, position bearing, wheel speed, and qualification reason.
Use the pose stream for source attribution. The older pursuit CSV labels all
assisted heading as IMU-assisted.

After the run, end the mission and manually park before sealing the field day
if possible. Choose **Open Post Mission**, confirm engine off, blades off and
handheld Pause, and use **Build Archive**. Download the archive and SHA-256
separately to the field laptop and verify the files off Tractor01. A browser
download transfers to the laptop. Copies to the NAS can be made from there.
Use **Resume Handheld Service** if manual movement is still required. This
restarts recording and the phone service. Reopen the local control page on GL
Wi-Fi, verify fresh Pause and select Manual on the handheld when ready. Build
another archive after parking to include those later MANUAL records.

If a service action fails, inspect its journal. The existing command-line
collector's `--resume` remains available when collection was interrupted after
acquisition stopped. For rollback, remove the two
`90-active-north-20261214.conf` overrides and the
`tractor-post-mission-20261214` sudoers file, restore the previous reviewed
checkout, reload systemd and reboot while parked.
