"""2026-12-01: evidence completeness/hash and safe shutdown collection gates."""
from pathlib import Path
import json
import tarfile
import tempfile
import time
import unittest
from unittest.mock import patch
from types import SimpleNamespace
from tractor_rpi.tools.collect_field_day_20261201 import digest,verify_archive,relevant,safety_gate,stopped_state,resume_status,assert_quiet

class CollectionTests(unittest.TestCase):
    def test_resume_builds_complete_archive_without_live_recorder_or_restarting(self):
        import contextlib,io,datetime as dt
        from tractor_rpi.tools import collect_field_day_20261201 as tool
        with tempfile.TemporaryDirectory() as temp:
            home=Path(temp);logs=home/'field_logs';day=logs/'2026-12-01';day.mkdir(parents=True)
            prior=day/'shutdown_evidence_prior';prior.mkdir()
            (prior/'safe_status_before_stop.json').write_text(json.dumps({'rpi_arbitrator':{'requested_mode':'PAUSE','actual_serial_output':'PAUSE'}}))
            (day/'raw_telemetry.jsonl').write_text('original bytes\n')
            phone=logs/'phone_arbitrator_production';phone.mkdir()
            for name in ('wifi_primary_control_20261201_test.jsonl','phone_flight_recorder_20261201_test.jsonl'):
                (phone/name).write_text('phone evidence\n')
            def capture(args,path,timeout=30):
                self.assertNotIn('start',args);self.assertNotIn('restart',args)
                path.write_text('exit_status=0\n');return 0
            def system(args,**kwargs):
                if args[0]=='pgrep':return SimpleNamespace(returncode=1)
                self.assertEqual(args[:2],['systemctl','show'])
                return SimpleNamespace(returncode=0,stdout='ActiveState=inactive\n'+('' if args[2].endswith('.timer') else 'MainPID=0\n'))
            with patch.object(tool,'capture',side_effect=capture),patch.object(tool,'current_boot_epoch',return_value=0), \
                 patch.object(tool.subprocess,'run',side_effect=system),patch.object(tool,'request') as ipc, \
                 patch.object(tool.os,'geteuid',return_value=0,create=True),patch.object(tool.os,'chown',create=True), \
                 patch.object(tool,'ZoneInfo',return_value=dt.timezone.utc), \
                 patch.dict('sys.modules',{'pwd':SimpleNamespace(getpwnam=lambda user:SimpleNamespace(pw_uid=1000,pw_gid=1000))}), \
                 contextlib.redirect_stdout(io.StringIO()):
                tool.main(['--date','2026-12-01','--parked-engine-off-pause','--resume'],logroot=logs,archive_home=home,legacy_root=home/'missing')
                ipc.assert_not_called()
            archive=next(home.glob('*.tgz'))
            with tarfile.open(archive) as tar:
                names=tar.getnames()
                self.assertIn('2026-12-01/raw_telemetry.jsonl',names)
                self.assertTrue(any('phone_logs/' in name and 'phone_flight_recorder_' in name for name in names))
                report=json.load(tar.extractfile(next(name for name in names if name.endswith('/collection_report.json'))))
                self.assertTrue(report['safe_status_is_previously_captured'])
            self.assertEqual(Path(str(archive)+'.sha256').read_text().split()[0],digest(archive))
            self.assertEqual((day/'raw_telemetry.jsonl').read_text(),'original bytes\n')

    def test_timer_requires_inactive_state_not_main_pid(self):
        self.assertTrue(stopped_state('pilog.timer',{'ActiveState':'inactive'}))
        self.assertFalse(stopped_state('pilog.timer',{'ActiveState':'active'}))
        self.assertFalse(stopped_state('producer.service',{'ActiveState':'inactive'}))
        self.assertFalse(stopped_state('producer.service',{'ActiveState':'failed','MainPID':'123'}))
        self.assertTrue(stopped_state('producer.service',{'ActiveState':'inactive','MainPID':'0'}))

    def test_resume_preserves_prior_pause_snapshot_and_rejects_old_boot(self):
        with tempfile.TemporaryDirectory() as temp:
            root=Path(temp);folder=root/'shutdown_evidence_test';folder.mkdir()
            path=folder/'safe_status_before_stop.json'
            p=dict(rpi_arbitrator=dict(requested_mode='PAUSE',actual_serial_output='PAUSE'))
            path.write_text(json.dumps(p))
            self.assertEqual(resume_status(root,path.stat().st_mtime-1),(p,str(path)))
            with self.assertRaisesRegex(RuntimeError,'same-boot'):resume_status(root,path.stat().st_mtime+1)

    def test_quiet_check_handles_timer_without_pid_and_never_restarts(self):
        def show(args,**kwargs):
            self.assertEqual(args[:2],['systemctl','show'])
            return SimpleNamespace(returncode=0,stdout='ActiveState=inactive\n'+('' if args[2].endswith('.timer') else 'MainPID=0\n'))
        with patch('tractor_rpi.tools.collect_field_day_20261201.subprocess.run',side_effect=show):assert_quiet()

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
