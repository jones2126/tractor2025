"""Phase 1 loss/recovery, transport and supervisor tests; no hardware (2026-11-25)."""
import copy
import importlib.util
import json
from pathlib import Path
import tempfile
import threading
import unittest
from unittest.mock import patch

from tractor_rpi.position_model import PoseModel, read_navigation
from tractor_rpi.calc_publish_position import PositionApp
from tractor_rpi.rpi_arbitrator_inputs_20261031 import RpiArbitratorInputCollector
from tractor_rpi.rpi_safety_supervisor_20261031 import RpiSafetySupervisor, SupervisorState
from tractor_rpi.rpi_command_lease_protocol_20261031 import RpiCommandMode
from tractor_rpi.testing.test_rpi_safety_supervisor_20261031 import inputs
from tractor_rpi.testing.test_calc_publish_position_20261117 import healthy, sample, MemoryRecorder


class Phase1Tests(unittest.TestCase):
    def model(self):
        m = PoseModel(lambda *a: None)
        m.bias = [0., 0., 0.]
        m.imu_start = -20.
        m.yaw.previous_rate = 1.
        m.last_imu = 0.
        healthy(m, 0.)
        m.navigation(0.)
        return m

    def drive(self, m, end, masked=True, fix='RTK Fixed'):
        m.heading_masked = masked
        nav = None
        start = int(round(m.last_imu*100))+1
        for i in range(start, int(round(end*100))+1):
            t = i/100
            healthy(m, t, fix=fix)
            m.apply_imu(sample('imu', 'sample', ((0,)*6, (0.,0.,1.), (0.,0.,1.)), t))
            nav = m.navigation(t)
        return nav

    def test_ten_seconds_from_loss_not_last_correction(self):
        m = self.model()
        nav = self.drive(m, 9.99)
        self.assertTrue(nav['supported'])
        self.assertEqual(nav['assisted_since'], .01)
        self.assertAlmostEqual(nav['heading_deg'], 340.01, places=2)
        self.assertFalse(self.drive(m, 10.02)['supported'])

    def test_rtk_loss_stops_immediately(self):
        self.assertFalse(self.drive(self.model(), .1, fix='RTK Float')['supported'])

    def test_imu_gap_invalidates_assistance(self):
        m = self.model()
        m.heading_masked = True
        healthy(m, .2)
        m.apply_imu(sample('imu','sample',((0,)*6,(0.,0.,0.),(0.,0.,1.)),.2))
        self.assertFalse(m.navigation(.2)['supported'])

    def test_gnss_heading_survives_stale_imu(self):
        m = self.model()
        healthy(m, 6.)
        self.assertTrue(m.navigation(6.)['supported'])

    def test_brief_recovery_does_not_reset_budget(self):
        m = self.model()
        self.drive(m, 3.)
        self.drive(m, 4., masked=False)
        nav = self.drive(m, 5.)
        self.assertEqual(nav['assisted_since'], .01)

    def test_stable_recovery_clears_producer_incident(self):
        m = self.model()
        self.drive(m, 2.)
        nav = self.drive(m, 7.1, masked=False)
        self.assertIsNone(nav['assisted_since'])

    def test_supervisor_speed_and_exact_expiry_and_latch(self):
        s = RpiSafetySupervisor()
        nav = dict(supported=True,position_confirmed=True,position_assisted=False,
                   heading_assisted=True,assisted_since=1.,monotonic_s=10.99)
        decision = s.evaluate(inputs(now_monotonic_s=10.99, phase1_enabled=True, navigation=nav))
        self.assertEqual(decision.drive,.5)
        nav['monotonic_s']=11.
        self.assertEqual(s.evaluate(inputs(now_monotonic_s=11.,phase1_enabled=True,navigation=nav)).state,
                         SupervisorState.PAUSE_LATCHED)
        nav.update(heading_assisted=False,monotonic_s=11.1)
        self.assertEqual(s.evaluate(inputs(now_monotonic_s=11.1,phase1_enabled=True,navigation=nav)).state,
                         SupervisorState.PAUSE_LATCHED)
        self.assertEqual(s.evaluate(inputs(requested_mode=RpiCommandMode.ESTOP)).mode,RpiCommandMode.ESTOP)

    def test_missing_pose_does_not_break_manual(self):
        d=RpiSafetySupervisor().evaluate(inputs(phase1_enabled=True,
                     requested_mode=RpiCommandMode.MANUAL_PERCENT))
        self.assertEqual(d.mode,RpiCommandMode.MANUAL_PERCENT)

    def test_file_freshness_boot_and_malformed_fail_closed(self):
        with tempfile.TemporaryDirectory() as d, patch('tractor_rpi.position_model.boot_identity',return_value='boot'):
            p=Path(d)/'navigation.json'
            nav=dict(schema=1,kind='phase1_navigation',boot_id='boot',monotonic_s=10.,
                     lat=40.,lon=-80.,heading_deg=359.,supported=True,
                     position_confirmed=True,position_assisted=False,
                     heading_confirmed=True,heading_assisted=False)
            p.write_text(json.dumps(nav))
            self.assertIsNotNone(read_navigation(10.1,p))
            self.assertIsNone(read_navigation(10.3,p))
            self.assertIsNone(read_navigation(9.,p))
            nav['boot_id']='previous-boot'
            p.write_text(json.dumps(nav))
            self.assertIsNone(read_navigation(10.,p))
            p.write_text('{')
            self.assertIsNone(read_navigation(10.,p))

    def test_imu_worker_failure_keeps_gnss_process_alive(self):
        stop=threading.Event()
        app=PositionApp({},None,MemoryRecorder(),stop)
        def failed(): raise OSError('I2C offline')
        app.worker('imu',failed)
        self.assertFalse(stop.is_set())
        self.assertIsNone(app.fault)

    def test_collector_uses_direct_pose_not_controller_raw_heading(self):
        collector=RpiArbitratorInputCollector(expected_route_sha256='a'*64,degraded_preauthorized=False)
        nav=dict(supported=True,position_confirmed=True)
        with patch.dict('os.environ',{'TRACTOR_PHASE1_SUPPORTED_POSE':'1'}), \
             patch('tractor_rpi.rpi_arbitrator_inputs_20261031.read_navigation',return_value=nav):
            joined=collector.build(now_monotonic_s=10.)
        self.assertTrue(joined.health.heading_valid_fixed)
        self.assertTrue(joined.health.rtk_fixed)
        self.assertFalse(joined.health.pure_pursuit_command_fresh)

    def test_controller_reads_same_pose_and_does_not_reapply_raw_heading_gate(self):
        p=Path(__file__).resolve().parents[1]/'pure-pursuit/pure_pursuit_controller_20261022.py'
        spec=importlib.util.spec_from_file_location('phase1_controller_test',p)
        controller=importlib.util.module_from_spec(spec);spec.loader.exec_module(controller)
        receiver=controller.GPSReceiver.__new__(controller.GPSReceiver)
        receiver._lock=threading.Lock();receiver._latest=dict(fatal_error=False)
        receiver._last_update=0;receiver.phase1_supported_pose=True
        nav=dict(lat=40.,lon=-80.,heading_deg=359.,monotonic_s=10.,supported=True)
        with patch('tractor_rpi.position_model.read_navigation',return_value=nav), \
             patch.object(controller.time,'monotonic',return_value=10.):
            pose=receiver.get_pose()
            self.assertEqual(pose['heading_compass_deg'],359.)
            self.assertTrue(receiver.is_drivable(pose)[0])
        with patch('tractor_rpi.position_model.read_navigation',return_value=None):
            self.assertIsNone(receiver.get_pose())

    def test_stale_or_unsupported_pose_cannot_authorize_auto(self):
        for nav in (None,dict(supported=False),dict(supported=True,position_confirmed=True,
                    position_assisted=False,monotonic_s=1.,heading_assisted=False)):
            with self.subTest(nav=nav):
                result=RpiSafetySupervisor().evaluate(inputs(phase1_enabled=True,navigation=nav))
                self.assertEqual(result.state,SupervisorState.PAUSE_LATCHED)


if __name__ == '__main__':
    unittest.main()
