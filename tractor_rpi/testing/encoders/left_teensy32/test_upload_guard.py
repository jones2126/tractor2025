"""Offline upload targeting checks; no loader, USB or serial device accessed."""
import importlib.util
from pathlib import Path
import unittest

ROOT = Path(__file__).parent
SPEC = importlib.util.spec_from_file_location("left_upload", ROOT / "upload_left.py")
guard = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(guard)


def device(path="1-2.3", product="0483", serial="5879620"):
    return dict(path=path, vendor="16c0", product=product, serial=serial)


class GuardTests(unittest.TestCase):
    def test_auto_reboot_refuses_other_connected_teensy(self):
        with self.assertRaises(RuntimeError):
            guard.require_only_left_teensy([device(), device("1-2.1", serial="16883790")])

    def test_auto_reboot_accepts_only_left(self):
        self.assertEqual(guard.require_only_left_teensy([device()]), "1-2.3")

    def test_soft_reboot_flags_only_in_explicit_mode(self):
        self.assertNotIn("-s", guard.loader_command("loader", "image.hex"))
        command = guard.loader_command("loader", "image.hex", soft_reboot=True)
        self.assertIn("-s", command)
        self.assertIn("-w", command)
        self.assertIn("--mcu=mk20dx256", command)

    def test_correct_left_identity_selected(self):
        self.assertEqual(guard.target_path([device(), device("1-2.1", serial="16883790")]), "1-2.3")

    def test_missing_or_duplicate_identity_refused(self):
        for inventory in ([], [device(), device("1-2.4")]):
            with self.assertRaises(RuntimeError):
                guard.target_path(inventory)

    def test_preexisting_programming_mode_refused(self):
        with self.assertRaises(RuntimeError):
            guard.target_path([device(), device("1-2.1", "0478", None)])

    def test_wrong_usb_location_or_two_bootloaders_refused(self):
        for inventory in ([device("1-2.1", "0478", None)],
                          [device("1-2.3", "0478", None), device("1-2.1", "0478", None)]):
            with self.assertRaises(RuntimeError):
                guard.bootloader_ready(inventory, "1-2.3")

    def test_correct_location_accepted_only_after_button(self):
        self.assertFalse(guard.bootloader_ready([device()], "1-2.3"))
        self.assertTrue(guard.bootloader_ready([device(product="0478", serial=None)], "1-2.3"))

    def test_encoder_motion_and_output_logic_remains_reference(self):
        reference = ROOT.parent / "wheel_encoder_status_20261117_reference.md"
        original = reference.read_text().split("```cpp\n", 1)[1].split("```", 1)[0]
        # Startup/read checks intentionally changed; sign, wrap, speed, cumulative
        # ticks, WARN qualification and ENC output retain their established logic.
        marker = "  int16_t delta_ticks ="
        actual = (ROOT / "src/main.cpp").read_text()
        self.assertEqual(actual[actual.index(marker):], original[original.index(marker):])

    def test_discovery_wait_is_recorded_as_error_not_motion(self):
        from tractor_rpi.position_model import parse_encoder,PoseModel
        line=b'ERR,L,65000,address_discovery_wait attempt=33 retry_ms=2000 ack40=0 valid40=0 ack43=0 valid43=0 bus_fault=0'
        kind,data=parse_encoder(line,'L')
        self.assertEqual(kind,'err')
        records=[];model=PoseModel(lambda channel,payload:records.append((channel,payload)))
        model.apply_encoder(dict(source='L',kind=kind,data=data,mono=65.,utc='2026-12-01T18:00:00Z'))
        self.assertEqual(model.wheels['L']['samples'],0)
        self.assertFalse(model.wheels['L']['valid'])
        self.assertEqual(records[-1][1]['event'],'encoder_err')
        self.assertIn('address_discovery_wait',records[-1][1]['data']['raw'])

    def test_selected_address_status_is_a_banner_not_a_sample(self):
        from tractor_rpi.position_model import parse_encoder
        self.assertEqual(parse_encoder(b'# address_selected,side=L,addr=0x40,attempt=33','L')[0],'banner')


if __name__ == "__main__":
    unittest.main()
