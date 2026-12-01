"""2026-11-29: simple latest-native-anchor candidate, hardware-free checks."""
import threading
import unittest
from unittest.mock import patch
from tractor_rpi.position_model import PoseModel
from tractor_rpi.calc_publish_position import PositionApp
from tractor_rpi.testing.test_calc_publish_position_20261117 import healthy, sample, FakeUdp, MemoryRecorder


class LatestAnchorTests(unittest.TestCase):
    def model(self, interval):
        m=PoseModel(lambda *args:None);m.bias=[0.,0.,0.];m.imu_start=-20.
        m.last_imu=0.;m.heading_anchor_interval_s=interval
        healthy(m,0.,heading=100.)
        return m

    def test_default_five_seconds_is_preserved(self):
        m=self.model(5.);healthy(m,.2,heading=105.)
        self.assertEqual(m.heading,100.)
        self.assertEqual(m.heading_anchor,0.)

    def test_latest_updates_once_per_native_measurement(self):
        m=self.model(0.);m.last_imu=.2;healthy(m,.2,heading=105.)
        self.assertEqual(m.heading,105.)
        anchor=m.heading_anchor
        m.correct_from_gnss(.21)
        self.assertEqual(m.heading_anchor,anchor)

    def test_latest_still_requires_healthy_heading_and_fixed_position(self):
        m=self.model(0.);healthy(m,.2,heading=105.,fix='RTK Float')
        self.assertEqual(m.heading,100.)
        m.heading_masked=True;healthy(m,.3,heading=110.)
        self.assertEqual(m.heading,100.)

    def test_fallback_integrates_and_retains_five_second_budget(self):
        m=self.model(0.);healthy(m,.01,heading=105.)
        m.heading_masked=True
        nav=None
        for i in range(2,1005):
            t=i/100;healthy(m,t,heading=110.)
            m.apply_imu(sample('imu','sample',((0,)*6,(0.,0.,-1.),(0.,0.,1.)),t))
            nav=m.navigation(t)
        self.assertAlmostEqual(m.heading,115.02,delta=.02)
        self.assertTrue(nav['heading_assisted'])
        self.assertFalse(nav['supported'])

    def test_option_has_no_ekf_and_does_not_change_raw_udp(self):
        packets=[]
        for enabled in ('0','1'):
            udp=FakeUdp();recorder=MemoryRecorder()
            with patch.dict('os.environ',{'TRACTOR_LATEST_HEADING_ANCHOR':enabled,'TRACTOR_EKF_OBSERVATION':'0','TRACTOR_PHASE1_SUPPORTED_POSE':'0'}):
                app=PositionApp({},None,recorder,threading.Event(),udp=udp)
            app.model.bias=[0.,0.,0.];app.model.last_imu=0.
            healthy(app.model,0.,heading=100.);healthy(app.model,.2,heading=105.)
            app.publish_navigation_if_due(.2)
            packets.append(udp.sent)
            self.assertIsNone(app.heading_observation)
            if enabled=='1':
                p=[p for c,p in recorder.records if c=='pose'][-1]
                self.assertEqual(p['heading_prediction_mode'],'LATEST_HEALTHY_NATIVE_GNSS_ANCHOR')
        self.assertEqual(packets[0],packets[1])


if __name__=='__main__':unittest.main()
