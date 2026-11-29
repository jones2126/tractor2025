"""2026-11-29: candidate estimation and production-isolation tests, no devices."""
import copy
import math
import os
import threading
import unittest
from unittest.mock import patch
from tractor_rpi.position_model import HeadingEKFObservation, HeadingObservationCandidates, PoseModel
from tractor_rpi.calc_publish_position import PositionApp, BootPositionApp
from tractor_rpi.testing.test_calc_publish_position_20261117 import healthy, sample, MemoryRecorder, FakeUdp


class EKFTests(unittest.TestCase):
    def test_wrap_and_bias_learning(self):
        f=HeadingEKFObservation();f.observe_heading(0.,359.)
        for i in range(1,2001):
            t=i/100;f.observe_gyro(t,2.)
            if i%20==0:f.observe_heading(t,359.)
        self.assertLess(abs((f.x[0]-359+180)%360-180),.5)
        self.assertAlmostEqual(f.x[2],2.,delta=.2)
        for i in range(3):
            self.assertGreaterEqual(f.p[i][i],0)
            for j in range(3):self.assertAlmostEqual(f.p[i][j],f.p[j][i],places=9)

    def test_gap_invalidates_until_new_reference(self):
        f=HeadingEKFObservation();f.observe_heading(0.,20.)
        f.observe_gyro(.2,5.)
        self.assertFalse(f.snapshot(.2)['available'])
        f.observe_heading(.2,21.)
        self.assertTrue(f.snapshot(.2)['available'])

    def test_gross_reference_jump_rejected(self):
        f=HeadingEKFObservation();f.observe_heading(0.,10.)
        f.observe_gyro(.01,0.)
        self.assertFalse(f.observe_heading(.01,100.))
        self.assertEqual(f.last_gnss,0.)
        self.assertEqual(f.counts['rejected'],1)

    def test_correlation_does_not_count_duplicate_models_independently(self):
        independent=HeadingEKFObservation(dict(model_correlation=0.,wheel_sigma_dps=5.,steering_sigma_dps=5.))
        correlated=HeadingEKFObservation(dict(model_correlation=.9,wheel_sigma_dps=5.,steering_sigma_dps=5.))
        for f in (independent,correlated):
            f.observe_heading(0.,10.);f.observe_models(0.,4.,4.)
        self.assertGreater(correlated.p[1][1],independent.p[1][1])

    def test_snapshot_is_read_only_and_never_control(self):
        f=HeadingEKFObservation();f.observe_heading(0.,100.)
        before=copy.deepcopy(f.__dict__)
        self.assertFalse(f.snapshot(.01)['valid_for_control'])
        self.assertEqual(f.__dict__,before)

    def test_time_and_configuration_guards(self):
        with self.assertRaises(ValueError):HeadingEKFObservation(dict(model_correlation=1.))
        with self.assertRaises(ValueError):HeadingEKFObservation(dict(gnss_sigma_deg=-1.))
        f=HeadingEKFObservation();f.observe_heading(1.,10.)
        with self.assertRaises(ValueError):f.observe_gyro(.5,0.)

    def test_enabled_observer_cannot_change_raw_gnss_or_navigation(self):
        apps=[]
        for enabled in ('0','1'):
            recorder=MemoryRecorder()
            with patch.dict(os.environ,{'TRACTOR_EKF_OBSERVATION':enabled,'TRACTOR_PHASE1_SUPPORTED_POSE':'0'}):
                app=PositionApp({},None,recorder,threading.Event(),udp=FakeUdp())
            app.model.bias=[0.,0.,0.];app.model.imu_start=-20.
            for i in range(101):
                t=i/100
                if i%20==0:healthy(app.model,t,heading=350.)
                item=sample('imu','sample',((0,)*6,(0.,0.,1.),(0.,0.,1.)),t)
                app.emit_sensor('imu',item);app.ingest_imu();app.update_pose()
            apps.append(app)
        self.assertEqual(apps[0].model.gps,apps[1].model.gps)
        self.assertEqual(apps[0].model.snapshot(1.),apps[1].model.snapshot(1.))
        self.assertEqual(apps[0].model.navigation(1.),apps[1].model.navigation(1.))
        self.assertIsNone(apps[0].heading_observation)
        self.assertGreater(apps[1].heading_observation.filters[0].counts['gnss'],0)

    def test_observer_fault_does_not_stop_producer(self):
        with patch.dict(os.environ,{'TRACTOR_EKF_OBSERVATION':'1'}):
            app=PositionApp({},None,MemoryRecorder(),threading.Event(),udp=FakeUdp())
        with patch.object(app.heading_observation,'ingest',side_effect=ValueError('diagnostic fault')):
            app.observe_heading_candidate(dict(source='imu',mono=1.))
        self.assertIsNone(app.heading_observation)
        self.assertEqual(app.heading_observation_error,'diagnostic fault')
        self.assertFalse(app.stop.is_set())

    def test_boot_path_records_candidate_and_snapshot_fault_keeps_udp_alive(self):
        recorder=MemoryRecorder();udp=FakeUdp()
        with patch.dict(os.environ,{'TRACTOR_EKF_OBSERVATION':'1','TRACTOR_PHASE1_SUPPORTED_POSE':'0'}):
            app=BootPositionApp({},None,recorder,threading.Event(),udp=udp)
        app.model.bias=[0.,0.,0.];app.model.imu_start=-20.
        healthy(app.model,0.)
        item=sample('imu','sample',((0,)*6,(0.,0.,0.),(0.,0.,1.)),.01)
        app.emit_sensor('imu',item);app.ingest_imu();app.update_pose()
        app.publish_navigation_if_due(.01)
        recorded=[p for c,p in recorder.records if c=='pose'][-1]
        self.assertIn('heading_observation',recorded)
        self.assertFalse(recorded['heading_observation']['valid_for_control'])
        with patch.object(app.heading_observation,'snapshot',side_effect=ValueError('snapshot failed')):
            app.publish_navigation_if_due(.1)
        self.assertEqual(len(udp.sent),8)
        self.assertIsNone(app.heading_observation)
        self.assertFalse(app.stop.is_set())

    def test_banners_do_not_clear_wheel_history_but_errors_do(self):
        candidate=HeadingObservationCandidates();candidate.wheels['L'].append((1.,.1,20))
        candidate.ingest(dict(source='L',kind='banner',mono=1.,data='ready'),None)
        self.assertTrue(candidate.wheels['L'])
        candidate.ingest(dict(source='L',kind='err',mono=1.,data='failed'),None)
        self.assertFalse(candidate.wheels['L'])


if __name__=='__main__':unittest.main()
