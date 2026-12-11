"""2026-12-01: signed odometry, shared allowance, fail closed and opt-in isolation."""
import unittest
from unittest.mock import patch
from types import SimpleNamespace
from pathlib import Path
import tempfile,contextlib,io,json,math,importlib.util
from tractor_rpi.position_model import PoseModel
from tractor_rpi.testing.test_calc_publish_position_20261117 import healthy, sample, enc
from tractor_rpi.testing.test_rpi_safety_supervisor_20261031 import inputs
from tractor_rpi.rpi_safety_supervisor_20261031 import RpiSafetySupervisor, SupervisorState
from tractor_rpi.rpi_safety_supervisor_20261031 import operator_guidance
from tractor_rpi.rpi_command_lease_protocol_20261031 import RpiCommandMode

class PositionAssistanceTests(unittest.TestCase):
    def model(self):
        m=PoseModel(lambda *a:None,scales={'L':1.6384,'R':1.6384},calibration_id='test')
        m.position_assistance_enabled=True
        m.heading_anchor_interval_s=0.
        m.bias=[0.,0.,0.];m.last_imu=0.;m.imu_start=-20.
        self.drive(m,.6)
        m.assisted_since=None;m.heading_healthy_since=.6
        return m

    def drive(self,m,end,fix='RTK Fixed',heading=0.,masked=False,ticks=100):
        m.heading_masked=masked
        start=int(round((m.last_imu or 0)*100))+1
        for i in range(start,int(round(end*100))+1):
            t=i/100
            m.apply_imu(sample('imu','sample',((0,)*6,(0.,0.,0.),(0.,0.,1.)),t))
            if i%20==0: healthy(m,t,fix=fix,heading=heading)
            # Deliberately offset right-wheel arrival by 30 ms.
            if i%10==0:m.apply_encoder(enc('L',t,ticks))
            if i%10==3:m.apply_encoder(enc('R',t,ticks))
            m.navigation(t)
        return m.navigation(end)

    def test_straight_distance_uses_common_clock_and_reviewed_scale(self):
        m=self.model();self.assertTrue(m.navigation(.6)['position_assistance_ready'])
        m.position_masked=True
        p0=m.assisted_position(.6)
        nav=self.drive(m,2.6)
        self.assertTrue(nav['supported']);self.assertTrue(nav['position_assisted'])
        self.assertTrue(nav['heading_confirmed'])
        self.assertAlmostEqual((nav['lat']-p0['lat'])*110540,.2,places=4)
        self.assertAlmostEqual(nav['lon'],-80.,places=8)

    def test_signed_reverse_does_not_turn_into_forward_distance(self):
        m=self.model();m.position_masked=True
        start=m.assisted_position(.6)['lat']
        nav=self.drive(m,1.6,ticks=-100)
        self.assertLess(nav['lat'],start)

    def test_one_budget_position_then_heading_no_reset(self):
        m=self.model();m.position_masked=True
        self.drive(m,3.)
        first=m.assisted_since
        self.drive(m,5.59,masked=True)
        self.assertEqual(m.assisted_since,first)
        self.assertTrue(m.navigation(5.59)['supported'])
        self.assertFalse(self.drive(m,5.62,masked=True)['supported'])

    def test_one_budget_heading_then_position(self):
        m=self.model();self.drive(m,3.,masked=True)
        first=m.assisted_since;m.position_masked=True
        self.drive(m,5.62,masked=True)
        self.assertEqual(m.assisted_since,first)
        self.assertFalse(m.navigation(5.62)['supported'])

    def test_missing_scale_stale_wheel_and_error_invalidate_position(self):
        for failure in ('scale','stale','error'):
            m=self.model();m.position_masked=True
            if failure=='scale':m.scales['L']=None
            if failure=='stale':m.wheels['L']['last']=-10
            if failure=='error':m.apply_encoder(sample('L','err',{'raw':'ERR'},.6))
            self.assertFalse(m.navigation(.6)['supported'],failure)

    def test_gap_cannot_recover_anchor_without_new_fixed_position(self):
        m=self.model();m.position_masked=True
        m.apply_encoder(sample('L','err',{'raw':'ERR'},.6))
        self.assertFalse(self.drive(m,1.6)['supported'])
        m.position_masked=False
        self.assertTrue(self.drive(m,2.6)['position_assistance_ready'])

    def test_supervisor_caps_position_and_both_and_retains_latch(self):
        for heading in (False,True):
            s=RpiSafetySupervisor()
            nav=dict(supported=True,position_confirmed=False,position_assisted=True,
                     position_assistance_enabled=True,heading_assisted=heading,
                     assisted_since=9.,monotonic_s=10.)
            d=s.evaluate(inputs(phase1_enabled=True,position_assistance_enabled=True,navigation=nav))
            self.assertEqual(d.drive,.5)
            self.assertEqual(s.evaluate(inputs(phase1_enabled=True,navigation=nav)).state,SupervisorState.PAUSE_LATCHED)

    def test_disabled_phase2_retains_immediate_position_stop(self):
        m=self.model();m.position_assistance_enabled=False
        self.assertFalse(self.drive(m,1.,fix='RTK Float')['supported'])

    def test_short_recovery_does_not_restart_position_budget(self):
        m=self.model();m.position_masked=True;self.drive(m,2.)
        first=m.assisted_since;m.position_masked=False;self.drive(m,3.)
        m.position_masked=True;self.drive(m,4.)
        self.assertEqual(m.assisted_since,first)

    def test_healthy_heading_keeps_anchoring_during_position_loss(self):
        m=self.model();m.position_masked=True
        nav=self.drive(m,1.6,heading=90.)
        self.assertTrue(nav['supported']);self.assertAlmostEqual(m.heading,90.)
        self.assertAlmostEqual(nav['heading_anchor_age_s'],0.)

    def test_stale_common_odometry_stops_before_shared_budget(self):
        m=self.model();m.position_masked=True
        m.last_imu=.9
        self.assertFalse(m.navigation(.9)['supported'])

    def test_position_assistance_supervisor_expiry_zero_and_lower_speeds(self):
        nav=dict(supported=True,position_confirmed=False,position_assisted=True,
                 position_assistance_enabled=True,heading_assisted=False,
                 assisted_since=5.1,monotonic_s=10.)
        for speed,expected in ((0.,0.),(.2,.2),(1.,.5)):
            d=RpiSafetySupervisor().evaluate(inputs(phase1_enabled=True,position_assistance_enabled=True,navigation=nav,pure_pursuit_speed_mps=speed))
            self.assertEqual(d.drive,expected)
        nav['assisted_since']=5.
        self.assertEqual(RpiSafetySupervisor().evaluate(inputs(phase1_enabled=True,position_assistance_enabled=True,navigation=nav)).state,SupervisorState.PAUSE_LATCHED)

    def test_guidance_distinguishes_expiry_settling_blocked_and_ready(self):
        nav=dict(supported=True,position_confirmed=True,position_assisted=False,heading_confirmed=True,monotonic_s=10.)
        p=SimpleNamespace(reacquire_state='TRACKING',wait_reason='',resume_guidance=None)
        i=inputs(phase1_enabled=True,navigation=nav)
        s=RpiSafetySupervisor();decision=s.evaluate(i)
        self.assertIn('AUTO running',operator_guidance(i,decision,p))
        # A held output can be ready while the operator acknowledges the latch.
        from dataclasses import replace
        decision=replace(decision,mode=RpiCommandMode.PAUSE)
        self.assertIn('Ready to resume',operator_guidance(i,decision,p))
        p.wait_reason='GPS/heading stable for 2.0/5.0 seconds'
        self.assertIn('checking stability',operator_guidance(i,decision,p))
        p.reacquire_state='BLOCKED';p.resume_guidance=dict(distance_m=2.,bearing_deg=270.,face_deg=180.)
        text=operator_guidance(i,decision,p)
        self.assertIn('2.0 m away',text);self.assertIn('270 deg',text);self.assertIn('180 deg',text)
        nav.update(supported=False,reason='assistance_expired')
        self.assertIn('expired',operator_guidance(i,decision,p))

    def test_field_activation_loads_reviewed_calibration_and_both_opt_ins(self):
        from tractor_rpi.archive.phase1_heading import field_test_20261125 as tool
        with tempfile.TemporaryDirectory() as d,patch.object(tool,'SYSTEMD_RUNTIME',Path(d)), \
             patch.object(tool,'HEADING_MASK_PATH',Path(d)/'no-mask'), \
             patch.object(tool.subprocess,'run',return_value=SimpleNamespace(returncode=0)),contextlib.redirect_stdout(io.StringIO()):
            tool.entrypoint(['enable','--boundary-auto','--position-assisted','--stationary-engine-off-pause'])
            for service in (tool.PRODUCER,tool.BRIDGE):
                settings=(Path(d)/(service+'.d')/'phase1-heading.conf').read_text()
                self.assertIn('TRACTOR_POSITION_ASSISTANCE=1',settings)
                if service==tool.PRODUCER:self.assertIn(str(tool.ENCODER_CALIBRATION),settings)

    def test_resume_point_is_advisory_same_window_and_distinct_bearing_heading(self):
        path=Path(__file__).resolve().parents[1]/'pure-pursuit/pure_pursuit_controller_20261022.py'
        spec=importlib.util.spec_from_file_location('position_resume_test',path)
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        c=module.PurePursuit.__new__(module.PurePursuit)
        c.path=[(0.,0.,0.,1.,1.),(10.,0.,0.,1.,1.)];c.cumulative_s=[0.,10.]
        c.path_phases=['test','test'];c.idx=0;c.progress_s=0.;c.reacquire_max_advance_m=2.
        c.reacquire_distance_m=2.;c.reacquire_heading_rad=math.pi/3
        c.ambiguity_distance_m=.2;c.ambiguity_progress_m=3.
        self.assertFalse(c.reacquire_forward(0.,3.,0.))
        self.assertEqual(c.progress_s,0.)
        self.assertAlmostEqual(c.resume_guidance['distance_m'],3.)
        self.assertAlmostEqual(c.resume_guidance['bearing_deg'],180.)
        self.assertAlmostEqual(c.resume_guidance['face_deg'],90.)

    def test_display_wire_rejects_nonfinite_or_out_of_range_guidance(self):
        from tractor_rpi.rpi_arbitrator_wire_20261031 import resume_guidance
        self.assertIsNone(resume_guidance(dict(distance_m=2.,bearing_deg=float('nan'),face_deg=90.)))
        self.assertIsNone(resume_guidance(dict(distance_m=2.,bearing_deg=360.,face_deg=90.)))

    def test_navigation_rejects_position_claim_without_provenance(self):
        from tractor_rpi.position_model import read_navigation
        m=self.model();m.position_masked=True;nav=m.navigation(.6)
        nav.update(boot_id='boot')
        with tempfile.TemporaryDirectory() as d,patch('tractor_rpi.position_model.boot_identity',return_value='boot'):
            p=Path(d)/'navigation.json';p.write_text(json.dumps(nav))
            self.assertIsNone(read_navigation(.6,p))
            nav['encoder_calibration_id']='a'*64;p.write_text(json.dumps(nav))
            self.assertIsNotNone(read_navigation(.6,p))

if __name__=='__main__':unittest.main()
