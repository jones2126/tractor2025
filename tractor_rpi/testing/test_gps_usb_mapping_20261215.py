"""Regression coverage for the Tractor01 USB receiver naming rules."""

from fnmatch import fnmatchcase
from pathlib import Path, PurePosixPath
from unittest import TestCase
from unittest.mock import MagicMock, Mock, patch

from tractor_rpi.gps_usb_mapping import CONTROLLER, ROLES, inspect_gps_mapping
from tractor_rpi.tractor_preflight import Check, run_checks


class GpsUsbMappingTests(TestCase):
    def setUp(self):
        self.devices = []
        self.links = {}
        self.nodes = {}
        self.tty = Mock()
        self.tty.glob.return_value = self.devices
        self.dev = MagicMock()
        self.dev.__truediv__.side_effect = self.dev_entry

    def dev_entry(self, name):
        entry = Mock(name=name)
        entry.is_symlink.return_value = name in self.links
        entry.resolve.return_value = self.links.get(name)
        entry.exists.return_value = True
        return self.nodes.setdefault(name, entry) if name.startswith('ttyACM') else entry

    def receiver(self, bus, port, name, controller=CONTROLLER):
        usb = PurePosixPath('/devices', controller, 'xhci-hcd.1', f'usb{bus}', f'{bus}-{port}')
        location = usb / f'{bus}-{port}:1.0' / 'tty' / name
        path, device = Mock(), MagicMock()
        path.name, path.parts = name, location.parts
        path.parent.parent.name = location.parent.parent.name
        path.parent.parent.parent = device
        device.name, device.parent.name = usb.name, usb.parent.name
        ids = {'idVendor': '1546\n', 'idProduct': '01a9\n'}
        device.__truediv__.side_effect = lambda attribute: Mock(
            read_text=Mock(return_value=ids[attribute]))
        tty = MagicMock(resolve=Mock(return_value=path))
        tty.name = name
        tty.__lt__.side_effect = lambda other: name < other.name
        self.devices.append(tty)
        return location

    def test_each_bus_number_matches_the_same_receiver_roles(self):
        recipe = Path(__file__).resolve().parents[1] / 'setup' / 'tractor01-gps-usb.rules'
        patterns = [line.split('DEVPATH=="')[1].split('"')[0] for line in recipe.read_text().splitlines()
                    if 'DEVPATH==' in line]
        for bus in (3, 4):
            for port, role in ROLES.items():
                tty_name = f'ttyACM{bus * 2 + port}'
                path = self.receiver(bus, port, tty_name)
                self.assertTrue(fnmatchcase(path.as_posix(), patterns[port - 1]))
                self.links[role] = self.dev / tty_name
            self.assertTrue(inspect_gps_mapping(self.tty, self.dev)[0])
            self.devices.clear()

    def test_swapped_or_missing_links_fail_and_installer_can_find_the_ports(self):
        self.receiver(3, 1, 'ttyACM1')
        self.receiver(3, 2, 'ttyACM6')
        self.links['gps-base-link'] = self.dev / 'ttyACM6'
        ok, detail, _ = inspect_gps_mapping(self.tty, self.dev)
        self.assertFalse(ok)
        self.assertIn('gps-base-link', detail)
        self.assertIn('gps-heading', detail)
        self.assertTrue(inspect_gps_mapping(self.tty, self.dev, require_links=False)[0])

    def test_other_controller_does_not_supply_a_missing_receiver(self):
        self.receiver(3, 1, 'ttyACM1')
        self.receiver(4, 2, 'ttyACM6', controller='other.usb')
        ok, detail, paths = inspect_gps_mapping(self.tty, self.dev, require_links=False)
        self.assertFalse(ok)
        self.assertIn('ttyACM6', detail)
        self.assertEqual(set(paths), {'gps-base-link'})

    def test_preflight_exits_before_waiting_for_gps_if_mapping_fails(self):
        with (patch('tractor_rpi.tractor_preflight.service_checks', return_value=[]),
              patch('tractor_rpi.tractor_preflight.device_checks', return_value=[
                  Check('GPS receiver port mapping', False, 'missing links'),
                  Check('/dev/teensy', True, 'present')]),
              patch('tractor_rpi.tractor_preflight.collect_gps_until_ready') as collect_gps,
              patch('builtins.print')):
            self.assertEqual(run_checks([]), 1)
        collect_gps.assert_not_called()
