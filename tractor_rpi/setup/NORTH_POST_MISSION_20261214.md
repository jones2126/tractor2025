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
The bridge and controller enforce the existing five-second shared assistance
allowance and 0.5 m/s assisted speed cap. Other missions continue to use
standard GNSS. Live parked and field validation are required on Tractor01.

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
