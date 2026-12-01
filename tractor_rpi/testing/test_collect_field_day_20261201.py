"""2026-12-01: evidence completeness/hash and safe shutdown collection gates."""
from pathlib import Path
import json
import tarfile
import tempfile
import time
import unittest
from unittest.mock import patch
from types import SimpleNamespace
from tractor_rpi.tools.collect_field_day_20261201 import digest,verify_archive,relevant,safety_gate

class CollectionTests(unittest.TestCase):
    def test_archive_verifies_all_bytes_and_missing_members_fail(self):
        with tempfile.TemporaryDirectory() as temp:
            root=Path(temp);day=root/'2026-12-01';day.mkdir()
            (day/'imu.jsonl').write_text('raw IMU\n');(day/'phone.jsonl').write_text('raw phone\n')
            hashes={p.name:digest(p) for p in day.iterdir()}
            target=root/'capture.tgz'
            with tarfile.open(target,'w:gz') as archive:archive.add(day,arcname=day.name)
            verify_archive(target,day.name,hashes)
            hashes['missing']='0'*64
            with self.assertRaisesRegex(RuntimeError,'mismatch'):verify_archive(target,day.name,hashes)

    def test_modified_source_hash_detects_archive_disagreement(self):
        with tempfile.TemporaryDirectory() as temp:
            root=Path(temp);day=root/'2026-12-01';day.mkdir();p=day/'status';p.write_text('before')
            hashes={p.name:digest(p)};p.write_text('after');target=root/'capture.tgz'
            with tarfile.open(target,'w:gz') as archive:archive.add(day,arcname=day.name)
            with self.assertRaises(RuntimeError):verify_archive(target,day.name,hashes)

    def test_prior_date_phone_session_modified_today_is_included(self):
        with tempfile.TemporaryDirectory() as temp:
            p=Path(temp)/'wifi_primary_control_20261130_235900.jsonl';p.write_text('{}\n')
            self.assertTrue(relevant(p,'2026-12-01',p.stat().st_mtime-1))

    def test_collector_refuses_active_controller_or_nonpause_before_any_stop(self):
        with patch('tractor_rpi.tools.collect_field_day_20261201.subprocess.run',return_value=SimpleNamespace(returncode=0)):
            with self.assertRaisesRegex(RuntimeError,'Close dashboard'):safety_gate()
        row=dict(monotonic_s=time.monotonic(),payload=dict(rpi_arbitrator=dict(requested_mode='MANUAL_PERCENT',actual_serial_output='MANUAL_PERCENT')))
        with patch('tractor_rpi.tools.collect_field_day_20261201.subprocess.run',return_value=SimpleNamespace(returncode=1)), \
             patch('tractor_rpi.tools.collect_field_day_20261201.request',return_value={'records':[row]}):
            with self.assertRaisesRegex(RuntimeError,'Select handheld Pause'):safety_gate()
            row['payload']['rpi_arbitrator']=dict(requested_mode='PAUSE',actual_serial_output='PAUSE')
            self.assertEqual(safety_gate(),row['payload'])

if __name__=='__main__':unittest.main()
