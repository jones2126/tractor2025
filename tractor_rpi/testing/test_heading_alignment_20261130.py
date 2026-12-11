"""2026-11-30: delayed correction, bounded assistance and geometric CTE."""
import importlib.util
from pathlib import Path
import unittest
from tractor_rpi.position_model import PoseModel,ASSISTED_LIMIT_S
from tractor_rpi.testing.test_calc_publish_position_20261117 import healthy,sample
from tractor_rpi.rpi_safety_supervisor_20261031 import RpiSafetySupervisor
from tractor_rpi.testing.test_rpi_safety_supervisor_20261031 import inputs

class AlignmentTests(unittest.TestCase):
    def model(self):
        m=PoseModel(lambda *a:None);m.bias=[0.,0.,0.];m.imu_start=-20.;m.last_imu=0.
        m.heading_anchor_interval_s=0.
        return m

    def test_delayed_recovery_corrects_heading_at_measurement_time(self):
        m=self.model();healthy(m,0.,fix='RTK Float',heading=238.)
        m.yaw.previous_rate=-40.
        # Source heading at 0.01, applied only after Fixed position at 0.20.
        for i in range(1,21):
            t=i/100
            m.apply_imu(sample('imu','sample',((0,)*6,(0.,0.,-40.),(0.,0.,1.)),t))
            if i==1:healthy(m,t,fix='RTK Float',heading=238.)
        m.gps['fix_quality']='RTK Fixed';m.gps_times['position']=.2
        m.correct_from_gnss(.2)
        self.assertAlmostEqual(m.heading,245.6)
        self.assertAlmostEqual(m.snapshot(.2)['heading_measurement_age_s'],.19)
        self.assertEqual(m.snapshot(.2)['heading_anchor_age_s'],0.)
        # Same native heading cannot apply again and erase integrated rotation.
        old=m.heading;m.correct_from_gnss(.21);self.assertEqual(m.heading,old)

    def test_no_history_for_old_heading_does_not_manufacture_alignment(self):
        m=self.model();healthy(m,.2,heading=100.)
        self.assertIsNone(m.heading)

    def test_assisted_speed_is_a_cap_and_zero_stays_zero(self):
        self.assertEqual(ASSISTED_LIMIT_S,5.)
        nav=dict(supported=True,position_confirmed=True,position_assisted=False,
                 heading_assisted=True,assisted_since=9.,monotonic_s=10.)
        for speed,expected in ((0.,0.),(.2,.2),(1.,.5)):
            d=RpiSafetySupervisor().evaluate(inputs(phase1_enabled=True,navigation=nav,pure_pursuit_speed_mps=speed))
            self.assertEqual(d.drive,expected)

    def test_route_distance_is_distinct_from_lookahead_lateral_error(self):
        path=Path(__file__).resolve().parents[1]/'pure-pursuit/pure_pursuit_controller_20261022.py'
        spec=importlib.util.spec_from_file_location('cte_detail',path)
        mod=importlib.util.module_from_spec(spec);spec.loader.exec_module(mod)
        c=mod.PurePursuit.__new__(mod.PurePursuit)
        c.path=[(0.,0.,0.,1.,1.),(10.,0.,0.,1.,1.)];c.cumulative_s=[0.,10.]
        p=c._segment_projection(0,2.,.3)
        self.assertAlmostEqual(p['distance'],.3)
        self.assertAlmostEqual(p['s'],2.)
        import math
        c.idx=0;c.progress_s=0.;c.tracking_window_m=6.;c.goal_reached=False
        c.pos_tol=.1;c.L=1.3;c.delta_max=1.
        c.compute_steering(2.,.3,math.pi/6)
        self.assertAlmostEqual(c._last_route_cte,.3)
        self.assertAlmostEqual(c._last_yt,-.5-.3*math.cos(math.pi/6))

    def test_boundary_package_preserves_full_previously_driven_route(self):
        from tractor_rpi.archive.phase1_heading import field_test_20261125 as tool
        data=tool.verify(tool.BOUNDARY_PACKAGE)
        self.assertEqual(data['route_sha256'],data['source_sha256'])
        self.assertEqual(data['assisted_limit_s'],5.)
        self.assertTrue(data['assisted_auto_approved'])
        self.assertEqual(data['waypoints'],3462)

    def test_boundary_activation_selects_latest_and_matching_route(self):
        import tempfile
        import contextlib
        import io
        from unittest.mock import patch
        from types import SimpleNamespace
        from tractor_rpi.archive.phase1_heading import field_test_20261125 as tool
        with tempfile.TemporaryDirectory() as d,patch.object(tool,'SYSTEMD_RUNTIME',Path(d)), \
             patch.object(tool,'HEADING_MASK_PATH',Path(d)/'no-mask'), \
             patch.object(tool.subprocess,'run',return_value=SimpleNamespace(returncode=0)), \
             contextlib.redirect_stdout(io.StringIO()):
            tool.entrypoint(['enable','--boundary-auto','--stationary-engine-off-pause'])
            producer=(Path(d)/(tool.PRODUCER+'.d')/'phase1-heading.conf').read_text()
            bridge=(Path(d)/(tool.BRIDGE+'.d')/'phase1-heading.conf').read_text()
            self.assertIn('TRACTOR_LATEST_HEADING_ANCHOR=1',producer)
            self.assertIn('TRACTOR_EKF_OBSERVATION=0',producer)
            self.assertIn(tool.verify(tool.BOUNDARY_PACKAGE)['route_sha256'],bridge)

    def test_boundary_run_rejects_old_contract(self):
        from unittest.mock import patch
        from tractor_rpi.archive.phase1_heading import field_test_20261125 as tool
        with patch.object(tool,'read_navigation',return_value={'supported':True}):
            with self.assertRaisesRegex(SystemExit,'Old producer'):
                tool.entrypoint(['run','--boundary-auto'])

    def test_boundary_run_uses_audit_proposals_and_boot_recorder(self):
        import tempfile
        import datetime as dt
        from unittest.mock import patch
        from types import SimpleNamespace
        from tractor_rpi.archive.phase1_heading import field_test_20261125 as tool
        nav=dict(supported=True,heading_confirmed=True,assisted_limit_s=5.,heading_alignment='SOURCE_TIME_GYRO_ALIGNED')
        with tempfile.TemporaryDirectory() as d,patch.object(tool,'read_navigation',return_value=nav), \
             patch.object(tool,'require_boundary_runtime'),patch.object(tool,'run') as commands, \
             patch.object(tool.subprocess,'run',return_value=SimpleNamespace(returncode=1)), \
             patch('builtins.input',return_value='RUN PHASE1 BLADES OFF'), \
             patch.object(tool,'ZoneInfo',return_value=dt.timezone(dt.timedelta(hours=-5))), \
             patch.object(tool.Path,'mkdir'):
            tool.entrypoint(['run','--boundary-auto'])
        actual=commands.call_args.args
        self.assertIn('--audit-file',actual)
        self.assertIn('--arbitrator-proposal-only',actual)
        self.assertIn('--phase1-supported-pose',actual)
        self.assertNotIn('--confirm-engine-off',commands.call_args_list[0].args)
        self.assertFalse(any('field_test_logger' in str(v) for v in actual))

if __name__=='__main__':unittest.main()
