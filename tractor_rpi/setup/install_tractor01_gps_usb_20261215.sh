#!/usr/bin/env bash
# Run parked with the engine and blades off and handheld in Pause.
set -euo pipefail

cd "$(dirname "$0")/../.."
target=/etc/udev/rules.d/99-tractor-rpi5-devices.rules
device_paths=$(python3 -m tractor_rpi.gps_usb_mapping --device-paths) || {
    printf '%s\n' "$device_paths" >&2
    exit 1
}
sudo -v
new_rules=$(mktemp)
trap 'rm -f "$new_rules"' EXIT

if [[ -f "$target" ]]; then
    # Keep the Teensy and any other local device rules.
    sed -E '/SYMLINK[[:space:]]*\+=[[:space:]]*"gps-(base-link|heading)"/d' "$target" > "$new_rules"
    sudo cp --backup=numbered "$target" "$target.pre-gps-port-change.bak"
fi
printf '\n' >> "$new_rules"
cat tractor_rpi/setup/tractor01-gps-usb.rules >> "$new_rules"

sudo systemctl stop calc-publish-position.service
sudo install -m 0644 "$new_rules" "$target.pending"
sudo mv -f "$target.pending" "$target"
sudo udevadm control --reload-rules
while IFS= read -r device; do
    sudo udevadm trigger --action=add "$device"
done <<< "$device_paths"
sudo udevadm settle --timeout=15
python3 -m tractor_rpi.gps_usb_mapping
sudo systemctl start calc-publish-position.service
systemctl is-active calc-publish-position.service
