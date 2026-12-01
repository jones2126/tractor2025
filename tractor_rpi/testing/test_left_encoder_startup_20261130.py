"""2026-11-30: targeted startup recovery guards; fake sysfs, no hardware."""
from pathlib import Path
import tempfile
import unittest
from unittest.mock import Mock
from unittest.mock import patch
from tractor_rpi.tools.encoders.left_startup_20261130 import run_startup, SERIAL, MARKER, ownership_check, OWNERSHIP_ATTEMPTS

SILENT=dict(bytes=0,samples=0,distinct_clocks=0)
HEALTHY=dict(bytes=2000,samples=40,distinct_clocks=40)


class StartupTests(unittest.TestCase):
    def test_heading_proof_cannot_use_other_prestart_exit_status(self):
        from tractor_rpi.tractor_preflight import heading_startup_configuration_check
        output=('{ argv[]=configure_dual_f9p_5hz_profile_20260923.py --heading-startup ; code=exited ; status=1 ; } '
                '{ argv[]=left_startup_20261130 ; code=exited ; status=0 ; }')
        with patch('tractor_rpi.tractor_preflight.command_output',return_value=(0,output)) as command:
            self.assertFalse(heading_startup_configuration_check().passed)
            command.assert_called_once()

    def setUp(self):
        self.temp=tempfile.TemporaryDirectory();self.addCleanup(self.temp.cleanup)
        self.root=Path(self.temp.name);self.usb=self.root/'usb';self.usb.mkdir()
        self.left=self.device('2-2.3',SERIAL)
        self.main=self.device('2-1','16883790')
        self.runtime=self.root/'runtime'
        self.sleep=Mock()

    def device(self,name,serial):
        path=self.usb/name;path.mkdir()
        for key,value in dict(serial=serial,idVendor='16c0',idProduct='0483',authorized='1').items():
            (path/key).write_text(value)
        return path

    def run_check(self,**options):
        args=dict(stopped=lambda:True,discover_device=lambda:'/dev/fake-left',
                  is_unowned=lambda p:True,read_probe=lambda p:HEALTHY,sleep=self.sleep)
        args.update(options)
        return run_startup(self.runtime,self.usb,**args)

    def test_healthy_encoder_is_not_reconnected(self):
        result=self.run_check()
        self.assertEqual(result['status'],'LEFT_REPORTING')
        self.sleep.assert_not_called()

    def test_silent_encoder_reauthorized_once_and_rediscovered_by_identity(self):
        discovery=Mock(side_effect=['/dev/fake-A','/dev/fake-B'])
        reader=Mock(side_effect=[SILENT,HEALTHY])
        result=self.run_check(discover_device=discovery,read_probe=reader)
        self.assertEqual(result['status'],'LEFT_RECOVERED')
        self.assertEqual(result['final_port'],'/dev/fake-B')
        self.sleep.assert_called_once_with(2)
        self.assertEqual((self.left/'authorized').read_text(),'1')
        self.assertEqual((self.main/'authorized').read_text(),'1')
        reader.assert_any_call('/dev/fake-B')
        self.assertEqual(self.run_check(read_probe=reader)['status'],'ALREADY_CHECKED_THIS_BOOT')
        self.assertEqual(reader.call_count,2)

    def test_err_rows_do_not_trigger_usb_recovery(self):
        result=self.run_check(read_probe=lambda p:dict(bytes=80,samples=0,distinct_clocks=0))
        self.assertEqual(result['status'],'LEFT_BYTES_WITHOUT_HEALTHY_SAMPLES')
        self.assertFalse(result['recovery_attempted'])
        self.sleep.assert_not_called()

    def test_owner_prevents_probe_and_recovery(self):
        reader=Mock()
        result=self.run_check(is_unowned=lambda p:False,read_probe=reader)
        reader.assert_not_called()
        self.assertIn('OWNED',result['status'])
        self.assertFalse((self.runtime/MARKER).exists())
        self.assertEqual(len(result['ownership_checks']),OWNERSHIP_ATTEMPTS)

    def test_transient_owner_release_allows_automatic_silent_recovery(self):
        owner=dict(unowned=False,returncode=0,stdout='123',stderr='/dev/fake-left:',owners='123 ModemManager')
        # Fixture process name is illustrative, not a diagnosis of Tractor01.
        result=self.run_check(is_unowned=Mock(side_effect=[owner,owner,dict(unowned=True),dict(unowned=True),dict(unowned=True)]),
                              read_probe=Mock(side_effect=[SILENT,HEALTHY]))
        self.assertEqual(result['status'],'LEFT_RECOVERED')
        self.assertEqual(result['ownership_checks'][0]['owners'],'123 ModemManager')
        self.assertEqual((self.main/'authorized').read_text(),'1')
        self.assertEqual(self.sleep.call_count,3)  # Two owner waits and one USB wait.

    def test_ownership_skip_does_not_disable_a_later_service_start(self):
        self.run_check(is_unowned=lambda port:False)
        self.assertEqual(self.run_check(read_probe=Mock(side_effect=[SILENT,HEALTHY]))['status'],'LEFT_RECOVERED')

    def test_failed_probe_is_reported_and_does_not_consume_recovery(self):
        result=self.run_check(read_probe=Mock(side_effect=OSError('port became busy')))
        self.assertEqual(result['status'],'LEFT_PROBE_FAILED')
        self.assertFalse((self.runtime/MARKER).exists())

    def test_fuser_diagnostics_and_check_errors_fail_closed(self):
        from types import SimpleNamespace
        with patch('tractor_rpi.tools.encoders.left_startup_20261130.subprocess.run',
                   return_value=SimpleNamespace(returncode=1,stdout='',stderr='')):
            self.assertTrue(ownership_check('/dev/test')['unowned'])
        for code,error in ((1,'permission denied'),(2,'bad check')):
            with patch('tractor_rpi.tools.encoders.left_startup_20261130.subprocess.run',
                       return_value=SimpleNamespace(returncode=code,stdout='',stderr=error)):
                detail=ownership_check('/dev/test')
                self.assertFalse(detail['unowned'])
                self.assertEqual(detail['stderr'],error)

    def test_active_producer_prevents_even_marker_creation(self):
        result=self.run_check(stopped=lambda:False)
        self.assertEqual(result['status'],'SKIPPED_PRODUCER_RUNNING')
        self.assertFalse(self.runtime.exists())

    def test_producer_started_during_owner_wait_prevents_probe(self):
        reader=Mock()
        result=self.run_check(stopped=Mock(side_effect=[True,False]),
                              is_unowned=Mock(side_effect=[False,True]),read_probe=reader)
        self.assertEqual(result['status'],'SKIPPED_PRODUCER_RUNNING')
        reader.assert_not_called()
        self.assertFalse((self.runtime/MARKER).exists())

    def test_owner_change_after_silent_probe_prevents_recovery(self):
        result=self.run_check(read_probe=lambda p:SILENT,is_unowned=Mock(side_effect=[True,False]))
        self.assertEqual(result['status'],'SKIPPED_OWNER_CHANGED')
        self.sleep.assert_not_called()

    def test_wrong_usb_identity_blocks_write(self):
        (self.left/'idProduct').write_text('0489')
        with self.assertRaisesRegex(RuntimeError,'identity changed'):
            self.run_check(read_probe=lambda p:SILENT)
        self.assertEqual((self.left/'authorized').read_text(),'1')

    def test_ambiguous_usb_serial_blocks_write(self):
        self.device('4-2',SERIAL)
        with self.assertRaisesRegex(RuntimeError,'exactly one'):
            self.run_check(read_probe=lambda p:SILENT)
        self.assertEqual((self.main/'authorized').read_text(),'1')

    def test_missing_device_has_bounded_wait(self):
        result=self.run_check(discover_device=lambda:None)
        self.assertEqual(result['status'],'LEFT_DEVICE_MISSING')
        self.assertEqual(self.sleep.call_count,20)

    def test_interruption_restores_authorization(self):
        def interrupted(_):raise KeyboardInterrupt()
        with self.assertRaises(KeyboardInterrupt):
            self.run_check(read_probe=lambda p:SILENT,sleep=interrupted)
        self.assertEqual((self.left/'authorized').read_text(),'1')

    def test_failed_recovery_never_repeats_in_same_boot(self):
        result=self.run_check(read_probe=lambda p:SILENT)
        self.assertEqual(result['status'],'LEFT_STILL_UNHEALTHY')
        self.assertEqual(self.run_check()['status'],'ALREADY_CHECKED_THIS_BOOT')


if __name__=='__main__':unittest.main()
