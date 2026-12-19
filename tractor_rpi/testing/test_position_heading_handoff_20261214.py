"""Hardware-free coverage of North's position-derived heading handoff."""

import json
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import TestCase
from unittest.mock import patch

from tractor_rpi.position_model import PoseModel, read_navigation, select_position_heading
from tractor_rpi.rpi_command_lease_protocol_20261031 import RpiCommandMode
from tractor_rpi.rpi_safety_supervisor_20261031 import RpiSafetySupervisor
from tractor_rpi.testing.test_calc_publish_position_20261117 import enc, healthy, sample
from tractor_rpi.testing.test_rpi_safety_supervisor_20261031 import inputs


def prior_pose():
    return dict(schema=1, kind='phase1_navigation', boot_id='test', lat=40., lon=-80.,
                heading_deg=4., heading_source='IMU_ASSISTED', supported=True,
                position_confirmed=True, position_assisted=False, position_fix_quality='RTK Fixed',
                heading_confirmed=False, heading_assisted=True, assisted_since=5.,
                heading_loss_since=5., monotonic_s=9.98, position_heading_enabled=True,
                position_heading_requires_recovery=False,
                position_heading=dict(heading_deg=92., fix_end_mono=9.8,
                                      forward_mps=.5, distance_m=.20, window_s=.4))


class PositionHeadingHandoffTests(TestCase):
    def test_producer_forward_handoff_then_fix_loss_latches_until_f9p_recovery(self):
        model = PoseModel(lambda *args: None, scales={'L': 1.6384, 'R': 1.6384})
        model.position_assistance_enabled = model.position_heading_enabled = True
        model.bias, model.last_imu = [0., 0., 0.], 0.
        apply_gps = model.apply_gps

        def moving_fix(event):
            if event['kind'] == 'gga':
                event['data']['lat'] += .3 * event['mono'] / 110540
            apply_gps(event)

        observed = {}
        with patch.object(model, 'apply_gps', side_effect=moving_fix):
            for i in range(1, 741):
                t = i / 100
                model.heading_masked = 80 <= i < 720
                model.apply_imu(sample('imu', 'sample', ((0,)*6, (0., 0., 0.), (0., 0., 1.)), t))
                if i % 20 == 0:
                    healthy(model, t, fix='RTK Float' if i == 620 else 'RTK Fixed', heading=4.)
                if i % 10 == 0:
                    model.apply_encoder(enc('L', t, ticks=300))
                if i % 10 == 3:
                    model.apply_encoder(enc('R', t, ticks=300))
                observed[i] = model.navigation(t)
        self.assertEqual(observed[579]['heading_source'], 'IMU_ASSISTED')
        self.assertEqual(observed[581]['heading_source'], 'LAT_LON_DERIVED')
        self.assertAlmostEqual(observed[581]['heading_deg'], 0.)
        self.assertTrue(observed[620]['position_heading_requires_recovery'])
        self.assertIsNotNone(observed[710]['position_heading'])
        self.assertFalse(observed[710]['supported'])
        self.assertEqual(observed[720]['heading_source'], 'GNSS')
        self.assertFalse(observed[720]['position_heading_requires_recovery'])

    def test_same_snapshot_crosses_deadline_without_a_pause(self):
        with TemporaryDirectory() as directory, patch('tractor_rpi.position_model.boot_identity',
                                                     return_value='test'):
            path = Path(directory) / 'navigation.json'
            path.write_text(json.dumps(prior_pose()))
            self.assertEqual(read_navigation(9.99, path)['heading_deg'], 4.)
            nav = read_navigation(10., path)
            decision = RpiSafetySupervisor(position_heading_handoff=True).evaluate(
                inputs(phase1_enabled=True, navigation=nav, pure_pursuit_speed_mps=1.))
            self.assertEqual(nav['heading_source'], 'LAT_LON_DERIVED')
            self.assertEqual(nav['heading_deg'], 92.)
            self.assertEqual(decision.mode, RpiCommandMode.AUTO_MPS)
            self.assertEqual(decision.drive, .5)

    def test_pose_published_during_control_tick_is_validated_at_file_read(self):
        with TemporaryDirectory() as directory, patch('tractor_rpi.position_model.boot_identity',
                                                     return_value='test'):
            path = Path(directory) / 'navigation.json'
            path.write_text(json.dumps(dict(prior_pose(), monotonic_s=10.001)))
            self.assertIsNone(read_navigation(10., path))

            with patch.object(Path, 'read_text', wraps=path.read_text) as read_file:
                def clock_after_read():
                    read_file.assert_called_once()
                    return 10.002

                with patch('tractor_rpi.position_model.time.monotonic', side_effect=clock_after_read):
                    nav = read_navigation(path=path)

            decision = RpiSafetySupervisor(position_heading_handoff=True).evaluate(
                inputs(phase1_enabled=True, navigation=nav, pure_pursuit_speed_mps=1.))
            self.assertEqual(decision.mode, RpiCommandMode.AUTO_MPS)
            self.assertEqual(decision.drive, .5)

            with patch('tractor_rpi.position_model.time.monotonic', return_value=10.252):
                self.assertIsNone(read_navigation(path=path))

    def test_expiry_conditions_and_explicit_bridge_opt_in(self):
        for patch_fields in (
            {'position_confirmed': False},
            {'position_fix_quality': 'RTK Float'},
            {'position_heading': None},
            {'position_heading': dict(prior_pose()['position_heading'], fix_end_mono=9.55)},
            {'position_heading_requires_recovery': True},
        ):
            with self.subTest(patch_fields=patch_fields):
                nav = select_position_heading(dict(prior_pose(), **patch_fields), 10.)
                supervisor = RpiSafetySupervisor(position_heading_handoff=True)
                self.assertFalse(nav['supported'])
                self.assertEqual(supervisor.evaluate(inputs(phase1_enabled=True, navigation=nav)).mode,
                                 RpiCommandMode.PAUSE)
        nav = select_position_heading(prior_pose(), 10.)
        self.assertEqual(RpiSafetySupervisor().evaluate(inputs(phase1_enabled=True, navigation=nav)).mode,
                         RpiCommandMode.PAUSE)

    def test_operator_ack_cannot_bypass_recovery_requirement(self):
        supervisor = RpiSafetySupervisor(position_heading_handoff=True)
        unavailable = select_position_heading(dict(prior_pose(), position_heading=None), 10.)
        self.assertEqual(supervisor.evaluate(inputs(phase1_enabled=True, navigation=unavailable)).mode,
                         RpiCommandMode.PAUSE)
        supervisor.reset_after_stopped_pause(physical_pause_active=True, stopped=True,
                                             operator_acknowledged=True)
        good_bearing = select_position_heading(prior_pose(), 10.)
        self.assertEqual(supervisor.evaluate(inputs(phase1_enabled=True, navigation=good_bearing)).mode,
                         RpiCommandMode.PAUSE)
        f9p = dict(good_bearing, heading_confirmed=True, heading_assisted=False, heading_source='GNSS')
        supervisor.evaluate(inputs(phase1_enabled=True, navigation=f9p, requested_mode=RpiCommandMode.PAUSE))
        supervisor.reset_after_stopped_pause(physical_pause_active=True, stopped=True,
                                             operator_acknowledged=True)
        self.assertEqual(supervisor.evaluate(inputs(phase1_enabled=True, navigation=f9p)).mode,
                         RpiCommandMode.AUTO_MPS)

    def test_loss_of_pose_feed_after_handoff_requires_f9p_recovery(self):
        supervisor = RpiSafetySupervisor(position_heading_handoff=True)
        nav = select_position_heading(prior_pose(), 10.)
        self.assertEqual(supervisor.evaluate(inputs(phase1_enabled=True, navigation=nav)).mode,
                         RpiCommandMode.AUTO_MPS)
        self.assertEqual(supervisor.evaluate(inputs(phase1_enabled=True, navigation=None)).mode,
                         RpiCommandMode.PAUSE)
        supervisor.reset_after_stopped_pause(physical_pause_active=True, stopped=True,
                                             operator_acknowledged=True)
        self.assertEqual(supervisor.evaluate(inputs(phase1_enabled=True, navigation=nav)).mode,
                         RpiCommandMode.PAUSE)

    def test_bearing_requires_continuous_fixed_fixes_and_signed_forward_travel(self):
        model = PoseModel(lambda *args: None)
        for t, metres in ((9.4, 0.), (9.6, .1), (9.8, .2)):
            model.record_position_heading_fix(t, dict(fix_quality='RTK Fixed', lat=40.+metres/110540,
                                                       lon=-80.))
        quality = dict(position_healthy=True, encoders={
            side: dict(fresh=True, valid=True, continuous=True, scale_calibrated=True)
            for side in ('L', 'R')})
        for side in ('L', 'R'):
            model.position_odometry[side].extend(((9.4, 0.), (9.6, .1), (9.8, .2)))
        bearing, reason = model.estimate_position_heading(10., quality)
        self.assertEqual(reason, 'qualified')
        self.assertAlmostEqual(bearing['heading_deg'], 0.)
        self.assertAlmostEqual(bearing['forward_mps'], .5)
        for side in ('L', 'R'):
            model.position_odometry[side] = type(model.position_odometry[side])(
                ((9.4, 0.), (9.6, -.1), (9.8, -.2)))
        self.assertEqual(model.estimate_position_heading(10., quality)[1], 'forward_speed_below_minimum')
        model.record_position_heading_fix(9.9, dict(fix_quality='DGPS', lat=40., lon=-80.))
        self.assertFalse(model.position_heading_fixes)
