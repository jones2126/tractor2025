"""Read-only verification of Tractor01's two direct USB F9P connections."""
from __future__ import annotations

import argparse
from pathlib import Path


CONTROLLER = '1f00300000.usb'
RECEIVER_IDS = ('1546', '01a9')
ROLES = {1: 'gps-base-link', 2: 'gps-heading'}


def inspect_gps_mapping(sys_tty=Path('/sys/class/tty'), dev_root=Path('/dev'), *, require_links=True):
    receivers = []
    ports = {}
    for tty in sorted(sys_tty.glob('ttyACM*')):
        try:
            path = tty.resolve(strict=True)
            interface = path.parent.parent
            usb_device = interface.parent
            ids = tuple((usb_device / name).read_text().strip() for name in ('idVendor', 'idProduct'))
        except OSError:
            continue
        if ids != RECEIVER_IDS:
            continue
        receivers.append(f'{tty.name} ({interface.name})')
        root = usb_device.parent.name
        if CONTROLLER not in path.parts or not root.startswith('usb') or not root[3:].isdigit():
            continue
        for port in ROLES:
            device_name = f'{root[3:]}-{port}'
            if usb_device.name == device_name and interface.name == f'{device_name}:1.0':
                ports.setdefault(port, []).append(path)

    found = ', '.join(receivers) or 'none'
    problems = []
    paths = {}
    for port, role in ROLES.items():
        matches = ports.get(port, [])
        if len(matches) != 1:
            problems.append(f'{role} expects one F9P on controller {CONTROLLER} port {port}')
            continue
        path = matches[0]
        paths[role] = path
        device = dev_root / path.name
        link = dev_root / role
        if require_links and (not device.exists() or not link.is_symlink() or link.resolve() != device):
            problems.append(f'{link} should point to {device}')
    if problems:
        return False, f'{" | ".join(problems)}. USB F9Ps seen: {found}.', paths
    detail = ', '.join(f'{role} → {path.name}' for role, path in paths.items())
    return True, detail, paths


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--device-paths', action='store_true',
                        help='Print the two sysfs device paths, even if the named links are missing')
    args = parser.parse_args()
    ok, detail, paths = inspect_gps_mapping(require_links=not args.device_paths)
    if ok and args.device_paths:
        for path in paths.values():
            print(path)
    else:
        print(detail)
    return 0 if ok else 1


if __name__ == '__main__':
    raise SystemExit(main())
