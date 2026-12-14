#!/usr/bin/env bash
# Run while stationary, engine off, blades off and handheld Pause.
set -euo pipefail

cd /home/al/tractor2025
setup=tractor_rpi/setup
calibration=/home/al/tractor2025/field_testing/sites/62_Collins_multi_boundary_20260915/mission_plans/20261201_ASSISTED_POSE_BOUNDARY_DRAFT_UNTESTED/encoder_calibration.json
test -r "$calibration"
sudo -v
for service in calc-publish-position tractor-teensy-bridge; do
    sudo install -d "/etc/systemd/system/$service.service.d"
    {
        printf '[Service]\nEnvironment=TRACTOR_PHASE1_SUPPORTED_POSE=1\nEnvironment=TRACTOR_POSITION_ASSISTANCE=1\n'
        printf 'Environment=TRACTOR_POSITION_HEADING_HANDOFF=1\n'
        if [[ $service == calc-publish-position ]]; then
            printf 'Environment=TRACTOR_ENCODER_CALIBRATION=%s\n' "$calibration"
        fi
    } | sudo tee "/etc/systemd/system/$service.service.d/90-active-north-20261214.conf" >/dev/null
done
for unit in tractor-post-mission-archive tractor-post-mission-resume; do
    sudo install -m 0644 "$setup/$unit.service" /etc/systemd/system/
done
rules=$(mktemp)
trap 'rm -f "$rules"' EXIT
cat > "$rules" <<'SUDOERS'
al ALL=(root) NOPASSWD: /usr/bin/systemctl start tractor-post-mission-archive.service, /usr/bin/systemctl start tractor-post-mission-resume.service
al ALL=(root) NOPASSWD: /usr/bin/systemctl stop tractor-startup-preflight.service pilog.timer pilog.service tractor-phone-arbitrator.service calc-publish-position.service, /usr/bin/systemctl stop tractor-telemetry-recorder.service
SUDOERS
sudo visudo -c -f "$rules"
sudo install -m 0440 "$rules" /etc/sudoers.d/tractor-post-mission-20261214
sudo systemctl daemon-reload
printf 'North and post-mission settings installed. Reboot while parked and run dashboard preflight.\n'
