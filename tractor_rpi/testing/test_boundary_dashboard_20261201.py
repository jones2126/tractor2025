"""2026-12-01: dashboard/voice to current starter; no hardware or HTTP listener."""
import threading
import unittest
from unittest.mock import patch,Mock
from tractor_rpi.archive.phase1_heading.boundary_dashboard_20261201 import configure
from tractor_rpi.testing.test_phone_outer_perimeter_dashboard_20261109 import FakeState,good_arbitrator

NAV=dict(supported=True,position_confirmed=True,heading_confirmed=True,assisted_limit_s=5.,heading_alignment='SOURCE_TIME_GYRO_ALIGNED')

class DashboardTests(unittest.TestCase):
    def setUp(self):self.d=configure()

    def test_voice_and_new_cte_labels_preserved(self):
        self.assertIn('START VOICE GUIDANCE',self.d.HTML)
        self.assertIn('Route CTE / lookahead yt',self.d.HTML)
        self.assertIn('physical transmission disengaged',self.d.HTML)
        self.assertIn('less than 5 seconds',self.d.HTML)
        self.assertIn('Position or heading support lost',self.d.HTML)
        self.assertIn('field_test_20261125.py',str(self.d.LAUNCHER))
        self.assertNotIn('run_outer_perimeter_20261104.sh',str(self.d.LAUNCHER))

    def test_ready_check_uses_pause_and_current_pose_not_communications_degraded(self):
        arb=good_arbitrator();arb['communications_degraded_preauthorized']=False
        with patch('tractor_rpi.archive.phase1_heading.boundary_dashboard_20261201.read_navigation',return_value=NAV):
            self.assertEqual(self.d.safe_to_start(FakeState(arb)),(True,''))
            for field,value in (('requested_mode','AUTO_MPS'),('actual_serial_output','AUTO_MPS'),('phone_link_fresh',False)):
                bad={**arb,field:value}
                self.assertFalse(self.d.safe_to_start(FakeState(bad))[0])

    def test_old_or_unsupported_pose_cannot_start(self):
        for nav in (None,{**NAV,'supported':False},{**NAV,'assisted_limit_s':10.}):
            with patch('tractor_rpi.archive.phase1_heading.boundary_dashboard_20261201.read_navigation',return_value=nav):
                self.assertFalse(self.d.safe_to_start(FakeState(good_arbitrator()))[0])

    def test_start_spawns_only_current_proposal_starter(self):
        state=FakeState(good_arbitrator());state.lock=threading.Lock()
        state.process=None;state.output=[]
        with patch('tractor_rpi.archive.phase1_heading.boundary_dashboard_20261201.read_navigation',return_value=NAV), \
             patch('tractor_rpi.archive.phase1_heading.boundary_dashboard_20261201.subprocess.Popen',return_value=Mock()) as spawn, \
             patch('tractor_rpi.archive.phase1_heading.boundary_dashboard_20261201.threading.Thread'):
            self.d.start_mission(state)
            args=spawn.call_args.args[0]
            self.assertIn('--boundary-auto',args);self.assertIn('--dashboard',args)
            self.assertIn('tractor_rpi.archive.phase1_heading.field_test_20261125',args)
            self.assertNotIn('bash',args)
            self.assertFalse(any('field_test_logger' in str(v) for v in args))
            with self.assertRaisesRegex(RuntimeError,'already active'):self.d.start_mission(state)

    def test_paused_geometry_preview_preserves_route_progress(self):
        import importlib.util
        from tractor_rpi.archive.phase1_heading.field_test_20261125 import ROOT
        spec=importlib.util.spec_from_file_location('preview_controller',ROOT/'tractor_rpi/pure-pursuit/pure_pursuit_controller_20261022.py')
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        c=module.PurePursuit.__new__(module.PurePursuit)
        c.path=[(0.,0.,0.,2.,1.),(10.,0.,0.,2.,1.)];c.cumulative_s=[0.,10.]
        c.idx=0;c.progress_s=0.;c.tracking_window_m=6.
        preview=c.tracking_preview(2.,.3,0.)
        self.assertAlmostEqual(preview['route_cross_track_err_m'],.3)
        self.assertAlmostEqual(preview['cross_track_err_m'],.3)
        self.assertEqual((c.idx,c.progress_s),(0,0.))

    def test_pause_readiness_sends_only_zero_proposal_health(self):
        import json
        import importlib.util
        from tractor_rpi.archive.phase1_heading.field_test_20261125 import ROOT
        spec=importlib.util.spec_from_file_location('preview_feed',ROOT/'tractor_rpi/pure-pursuit/pure_pursuit_arbitrator_feed_20261031.py')
        feed=importlib.util.module_from_spec(spec);spec.loader.exec_module(feed)
        payload=dict(controller_state='WAITING',gps_age_s=.1,fix_quality='RTK Fixed',
            head_valid=True,heading_carrier='fixed',heading_accuracy_deg=.5,path_progress_m=0.,
            cross_track_err_m=.2,ready_in_operator_pause=True,driving=False)
        for speed,expected in ((0.,'RUNNING'),(.5,'WAITING')):
            sock=Mock();wrapped=feed.SafetyDuplicatingSocket(sock,telemetry_port=6012,safety_port=6015,route_sha256='a'*64)
            wrapped.sendto(json.dumps({**payload,'speed_cmd_mps':speed}).encode(),('127.0.0.1',6012))
            sent=json.loads(sock.sendto.call_args_list[-1].args[0])
            self.assertEqual(sent['controller_state'],expected)
            self.assertEqual(sent['speed_cmd_mps'],speed)
            self.assertEqual(sent['steer_normalized'],0.)

if __name__=='__main__':unittest.main()
