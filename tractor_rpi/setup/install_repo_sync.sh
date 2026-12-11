#!/bin/bash
# 2026-12-11: install the sync script used by the Tractor01 Startup page.
# Installs unit files only. Apply on the target during a parked deployment.
set -eu
script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
repo_dir="$(cd "$script_dir/../.." && pwd)"
owner=$(stat -c %U "$repo_dir")
sudo touch /var/log/repo_sync.log
sudo chown "$owner" /var/log/repo_sync.log
sudo install -m 0755 "$script_dir/repo_sync_check_20261211.sh" /usr/local/bin/repo_sync_check_20261211.sh
sudo tee /etc/systemd/system/repo-sync.service > /dev/null << SERVICE
[Unit]
Description=Verify and fast-forward tractor2025 at boot
Wants=network-online.target
After=network-online.target

[Service]
Type=oneshot
User=$owner
RuntimeDirectory=tractor-repo-sync
RuntimeDirectoryPreserve=yes
ExecStart=/usr/local/bin/repo_sync_check_20261211.sh "$repo_dir"
TimeoutStartSec=120
RemainAfterExit=yes

[Install]
WantedBy=multi-user.target
SERVICE
sudo systemctl daemon-reload
sudo systemctl enable repo-sync.service
printf '%s\n' 'Boot sync installed. Reboot or run systemctl restart repo-sync.service while parked.'
