"""2026-12-11 regression tests for the preview handoff and proposal lifetime."""

import importlib.util
import subprocess
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

from tractor_rpi.teensy_serial_bridge_rpi_arbitrator_20261211 import DashboardRunReceiver


SOURCE = Path(__file__).resolve().parents[1] / 'pure-pursuit/mission_dashboard_20261211.py'
SPEC = importlib.util.spec_from_file_location('active_dashboard', SOURCE)
APP = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(APP)
ROUTE = b'40 -80 0 1.5 0.3\n40.00001 -80 0 1.5 0.3\n'


class ActiveMissionsTests(unittest.TestCase):
    def test_dashboard_advertises_zerotier_even_when_lan_is_available(self):
        with tempfile.TemporaryDirectory() as temp:
            runtime = Path(temp)
            server = Mock(server_port=8088)
            server_context = unittest.mock.MagicMock()
            server_context.__enter__.return_value = server
            with (patch.object(APP, 'RUNTIME', runtime),
                  patch.object(APP, 'install_view'),
                  patch.object(APP.sys, 'argv', [str(SOURCE)]),
                  patch.object(APP.secrets, 'token_urlsafe', return_value='test-key'),
                  patch.object(APP.dashboard, 'ThreadingHTTPServer', return_value=server_context),
                  patch.object(APP.dashboard, 'discover_lan_addresses', return_value=['192.168.8.20']),
                  patch.object(APP.threading, 'Thread') as thread):
                server.serve_forever.side_effect = lambda: self.assertEqual(
                    (runtime / 'dashboard-url.txt').read_text().strip(),
                    'http://192.168.193.76:8088/?key=test-key')
                APP.main()
                self.assertEqual(thread.call_args.kwargs['args'],
                                 ('http://192.168.193.76:8088/?key=test-key',))

    def test_invalid_row_blocks_the_whole_preview(self):
        with self.assertRaisesRegex(ValueError, 'row 2'):
            APP.route_payload(ROUTE.splitlines()[0] + b'\n40 -80 nan 1.5 0.3\n' + ROUTE)

    def test_saved_input_uses_synced_preview_bytes(self):
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            def git(*args):
                return subprocess.check_output(['git', *args], cwd=root, stderr=subprocess.DEVNULL)
            git('init', '-b', 'main')
            active = root / 'missions/active'
            active.mkdir(parents=True)
            mission = active / 'North.txt'
            mission.write_bytes(ROUTE)
            git('add', '--', 'missions/active/North.txt')
            git('-c', 'user.email=test@example.invalid', '-c', 'user.name=Test', 'commit', '-m', 'Route')
            commit = git('rev-parse', 'HEAD').decode().strip()
            runtime = root / 'run'
            runtime.mkdir()
            status = runtime / 'status'
            status.write_text(f'ok\n{commit}\n{commit}\nSynced\n', encoding='utf-8')
            state = APP.dashboard.MissionState()
            state.bridge['rpi_arbitrator'] = {'mission_authority': 'dashboard_run'}
            process = Mock()
            with patch.multiple(APP, ROOT=root, RUNTIME=runtime, SYNC_STATUS=status, FIELD_LOGS=root/'logs'):
                missions = APP.ActiveMissions(state)
                preview = missions.preview('North.txt')
                mission.write_bytes(b'changed after preview')
                with self.assertRaisesRegex(RuntimeError, 'preflight'):
                    missions.start('North.txt', preview['preview'])
                missions.preflight, missions.preflight_commit = 'PASS', commit
                with (patch.object(APP, 'synced_commit', return_value=commit),
                      patch.object(APP.dashboard, 'safe_to_start', return_value=(True, '')),
                      patch.object(APP.subprocess, 'Popen', return_value=process) as spawn,
                      patch.object(APP.threading, 'Thread')):
                    missions.start('North.txt', preview['preview'])
                args = spawn.call_args.args[0]
                self.assertEqual(Path(args[3]).read_bytes(), ROUTE)
                self.assertNotIn('--audit-file', args)
                self.assertEqual((runtime/'active-run').read_text().strip(),
                                 spawn.call_args.kwargs['env']['TRACTOR_MISSION_RUN_ID'])

    def test_only_current_run_proposals_are_usable(self):
        with tempfile.TemporaryDirectory() as temp:
            path = Path(temp) / 'active-run'
            receiver = DashboardRunReceiver(path, degraded=False)
            payload = dict(schema=1, kind='pure_pursuit_safety',
                           mission_run_id='1'*32, safety_sequence=9, controller_state='RUNNING',
                           speed_cmd_mps=0.3, steer_normalized=0, gps_age_s=0.05,
                           fix_quality='RTK Fixed', head_valid=True, heading_carrier='fixed',
                           heading_accuracy_deg=0.2, path_progress_m=12, cross_track_err_m=0.3)
            receiver.ingest(payload, now_monotonic_s=1)
            self.assertFalse(receiver.collector.build(now_monotonic_s=1).health.route_defined)
            path.write_text('1'*32, encoding='ascii')
            receiver.ingest(payload, now_monotonic_s=1)
            self.assertTrue(receiver.collector.build(now_monotonic_s=1).health.route_defined)
            path.write_text('2'*32, encoding='ascii')
            receiver.ingest(payload, now_monotonic_s=1.1)
            self.assertFalse(receiver.collector.build(now_monotonic_s=1.1).health.route_defined)
            receiver.ingest(dict(payload, mission_run_id='2'*32, safety_sequence=1, path_progress_m=0),
                            now_monotonic_s=1.2)
            self.assertTrue(receiver.collector.build(now_monotonic_s=1.2).health.route_defined)
            path.unlink()
            self.assertFalse(receiver.collector.build(now_monotonic_s=1.3).health.route_defined)
