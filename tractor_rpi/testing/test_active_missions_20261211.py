"""2026-12-11 regression tests for the preview handoff and proposal lifetime."""

import importlib.util
import os
import subprocess
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

from tractor_rpi.teensy_serial_bridge_rpi_arbitrator_20261211 import DashboardRunReceiver
from tractor_rpi.rpi_safety_supervisor_20261031 import navigation_advisory
from tractor_rpi import post_mission_20261214


SOURCE = Path(__file__).resolve().parents[1] / 'pure-pursuit/mission_dashboard_20261211.py'
SPEC = importlib.util.spec_from_file_location('active_dashboard', SOURCE)
APP = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(APP)
ROUTE = b'40 -80 0 1.5 0.3\n40.00001 -80 0 1.5 0.3\n'


class ActiveMissionsTests(unittest.TestCase):
    def test_north_requires_reviewed_fresh_confirmed_pose(self):
        from tractor_rpi.calc_publish_position import load_scales
        _, calibration_id = load_scales(APP.ENCODER_CALIBRATION)
        nav = dict(supported=True, position_confirmed=True, heading_confirmed=True,
                   position_assistance_enabled=True, position_assistance_ready=True,
                   encoder_calibration_id=calibration_id, assisted_limit_s=5.0,
                   speed_mps=0.5, heading_alignment='SOURCE_TIME_GYRO_ALIGNED')
        with patch.object(APP, 'read_navigation', return_value=nav):
            with self.assertRaisesRegex(RuntimeError, 'North requires'):
                APP.require_north_assistance({})
            APP.require_north_assistance({'north_assistance_configured': True})
            nav['position_assistance_ready'] = False
            with self.assertRaisesRegex(RuntimeError, 'North requires'):
                APP.require_north_assistance({'north_assistance_configured': True})

    def test_bridge_scopes_assistance_to_marked_run_and_diagnostic_grants_nothing(self):
        with tempfile.TemporaryDirectory() as temp, patch.dict(os.environ, {
                'TRACTOR_PHASE1_SUPPORTED_POSE': '1', 'TRACTOR_POSITION_ASSISTANCE': '1'}):
            path = Path(temp) / 'active-run'
            receiver = DashboardRunReceiver(path, degraded=False)
            path.write_text('1'*32, encoding='ascii')
            receiver.collector.refresh_run()
            self.assertEqual(receiver.collector.assisted_pose_modes(), (False, False))
            path.with_name('active-assisted-run').write_text('2'*32, encoding='ascii')
            path.write_text('2'*32, encoding='ascii')
            receiver.ingest(dict(kind='pure_pursuit_diagnostic', mission_run_id='2'*32,
                                 wait_reason='heading carrier=none'), now_monotonic_s=1)
            self.assertEqual(receiver.collector.assisted_pose_modes(), (True, True))
            self.assertIsNone(receiver.collector.pure_pursuit_command)
            self.assertEqual(receiver.collector.diagnostic, (1, 'heading carrier=none'))
            path.unlink()
            receiver.collector.refresh_run()
            self.assertIsNone(receiver.collector.diagnostic)
            self.assertEqual(receiver.collector.assisted_pose_modes(), (False, False))

    def test_handheld_distinguishes_heading_and_position_without_masking_other_faults(self):
        hold = 'local safety check failed: pure_pursuit_command_fresh'
        self.assertIn('GPS fix degraded', navigation_advisory("fix_quality='DGPS'", hold))
        self.assertIn('GNSS heading degraded', navigation_advisory("heading carrier='none'", hold))
        other = 'local safety check failed: transmission_control_healthy'
        self.assertEqual(navigation_advisory("heading carrier='none'", other), other)

    def test_post_mission_refuses_active_controller_and_invalidates_preflight(self):
        missions = APP.ActiveMissions(APP.dashboard.MissionState())
        missions.active_preview = {'name': 'North.txt'}
        with self.assertRaisesRegex(RuntimeError, 'End Mission'):
            missions.post_mission.start('build')
        missions.active_preview = None
        missions.preflight = 'PASS'
        with patch.object(post_mission_20261214.threading, 'Thread') as thread:
            missions.post_mission.start('build')
        self.assertEqual(missions.preflight, 'NOT RUN')
        self.assertTrue(missions.post_mission.snapshot()['busy'])
        self.assertEqual(thread.call_args.kwargs['args'],
                         ('build', 'tractor-post-mission-archive.service'))

    def test_post_mission_only_exposes_pair_created_by_successful_service(self):
        missions = APP.ActiveMissions(APP.dashboard.MissionState())
        archive = 'field_day_20261214_20261214T150000_000000Z.tgz'
        with tempfile.TemporaryDirectory() as temp, patch.object(
                post_mission_20261214, 'ARCHIVE_DIRECTORY', Path(temp)):
            def collect(*args, **kwargs):
                (Path(temp) / archive).touch()
                (Path(temp) / (archive + '.sha256')).touch()
            with patch.object(post_mission_20261214.subprocess, 'run', side_effect=collect):
                missions.post_mission.run('build', 'tractor-post-mission-archive.service')
            self.assertEqual(missions.post_mission.snapshot()['archive'], archive)
            with self.assertRaises(ValueError):
                missions.post_mission.archive_paths('../secret')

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
