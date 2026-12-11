"""Regression tests for expected preflight stops and activation state (2026-11-28)."""
import contextlib
import io
from pathlib import Path
import subprocess
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from tractor_rpi.archive.phase1_heading import field_test_20261125 as tool
from tractor_rpi import calc_publish_position as producer
from tractor_rpi.testing.test_calc_publish_position_20261117 import MemoryRecorder
import json
import threading


class FieldToolTests(unittest.TestCase):
    def test_latest_anchor_setting_disables_ekf_and_only_changes_producer(self):
        with tempfile.TemporaryDirectory() as d, \
             patch.object(tool,'SYSTEMD_RUNTIME',Path(d)), \
             patch.object(tool,'HEADING_MASK_PATH',Path(d)/'no-mask'), \
             patch.object(tool,'verify',return_value={'route_sha256':'a'*64}), \
             patch.object(tool.subprocess,'run',return_value=SimpleNamespace(returncode=0)), \
             contextlib.redirect_stdout(io.StringIO()):
            tool.entrypoint(['enable','--stationary-engine-off-pause','--latest-heading-anchor'])
            settings=(Path(d)/(tool.PRODUCER+'.d')/'phase1-heading.conf').read_text()
            bridge=(Path(d)/(tool.BRIDGE+'.d')/'phase1-heading.conf').read_text()
            self.assertIn('TRACTOR_LATEST_HEADING_ANCHOR=1',settings)
            self.assertIn('TRACTOR_EKF_OBSERVATION=0',settings)
            self.assertNotIn('TRACTOR_LATEST_HEADING_ANCHOR',bridge)
            self.assertIn('TRACTOR_COMMUNICATIONS_DEGRADED=5S_TIME_ONLY',bridge)
            self.assertNotIn('TRACTOR_COMMUNICATIONS_DEGRADED=DISABLED',bridge)
            self.assertFalse(tool.ASSISTED_AUTO_APPROVED)

    def test_observation_setting_only_on_producer(self):
        with tempfile.TemporaryDirectory() as d, \
             patch.object(tool,'SYSTEMD_RUNTIME',Path(d)), \
             patch.object(tool,'HEADING_MASK_PATH',Path(d)/'no-mask'), \
             patch.object(tool,'verify',return_value={'route_sha256':'a'*64}), \
             patch.object(tool.subprocess,'run',return_value=SimpleNamespace(returncode=0)), \
             contextlib.redirect_stdout(io.StringIO()):
            tool.entrypoint(['enable','--stationary-engine-off-pause','--ekf-observation'])
            producer_settings=(Path(d)/(tool.PRODUCER+'.d')/'phase1-heading.conf').read_text()
            bridge_settings=(Path(d)/(tool.BRIDGE+'.d')/'phase1-heading.conf').read_text()
            self.assertIn('TRACTOR_EKF_OBSERVATION=1',producer_settings)
            self.assertNotIn('TRACTOR_EKF_OBSERVATION',bridge_settings)
            self.assertFalse(tool.ASSISTED_AUTO_APPROVED)

    def test_mask_reaches_production_boot_ingestion_and_expires(self):
        for app_type in (producer.PositionApp, producer.BootPositionApp):
            with self.subTest(app=app_type.__name__), tempfile.TemporaryDirectory() as d:
                p=Path(d)/'mask.json'
                p.write_text(json.dumps(dict(boot_id='boot',start=10.,duration_s=6.)))
                app=app_type({},None,MemoryRecorder(),threading.Event())
                app.phase1=True;app.boot_id='boot'
                with patch.object(producer,'HEADING_MASK_PATH',p), \
                     patch.object(producer.time,'monotonic',return_value=11.):
                    app.update_pose()
                    self.assertTrue(app.model.heading_masked)
                with patch.object(producer,'HEADING_MASK_PATH',p), \
                     patch.object(producer.time,'monotonic',return_value=16.):
                    app.update_pose()
                    self.assertFalse(app.model.heading_masked)

    def test_initial_failure_changes_no_settings_or_services(self):
        with patch.object(tool, 'verify', return_value={'route_sha256':'a'*64}), \
             patch.object(tool.subprocess,'run',return_value=SimpleNamespace(returncode=1)) as commands, \
             patch.object(Path,'write_text') as writes, contextlib.redirect_stdout(io.StringIO()):
            with self.assertRaisesRegex(SystemExit,'No Phase 1 settings or services were changed'):
                tool.entrypoint(['enable','--stationary-engine-off-pause'])
            writes.assert_not_called()
            commands.assert_called_once_with(tool.PREFLIGHT,cwd=tool.ROOT,check=False)

    def test_post_activation_failure_reports_settings_remain(self):
        with tempfile.TemporaryDirectory() as d, \
             patch.object(tool,'SYSTEMD_RUNTIME',Path(d)), \
             patch.object(tool,'HEADING_MASK_PATH',Path(d)/'no-mask'), \
             patch.object(tool,'verify',return_value={'route_sha256':'a'*64}), \
             patch.object(tool.subprocess,'run',side_effect=[SimpleNamespace(returncode=x) for x in (0,0,0,0,1)]), \
             contextlib.redirect_stdout(io.StringIO()):
            with self.assertRaisesRegex(SystemExit,'Those changes remain applied'):
                tool.entrypoint(['enable','--stationary-engine-off-pause'])
            self.assertTrue((Path(d)/(tool.PRODUCER+'.d')/'phase1-heading.conf').exists())

    def test_disable_removes_settings_even_when_followup_preflight_fails(self):
        with tempfile.TemporaryDirectory() as d, \
             patch.object(tool,'SYSTEMD_RUNTIME',Path(d)), \
             patch.object(tool,'HEADING_MASK_PATH',Path(d)/'no-mask'), \
             patch.object(tool,'verify',return_value={'route_sha256':'a'*64}), \
             patch.object(tool.subprocess,'run',side_effect=[SimpleNamespace(returncode=x) for x in (0,0,0,1)]), \
             contextlib.redirect_stdout(io.StringIO()):
            for service in (tool.PRODUCER,tool.BRIDGE):
                p=Path(d)/(service+'.d')/'phase1-heading.conf'
                p.parent.mkdir();p.write_text('test')
            with self.assertRaisesRegex(SystemExit,'Rollback settings removed'):
                tool.entrypoint(['disable','--stationary-engine-off-pause'])
            self.assertFalse((Path(d)/(tool.PRODUCER+'.d')/'phase1-heading.conf').exists())

    def test_service_command_failure_has_no_called_process_error(self):
        with patch.object(tool,'main',side_effect=RuntimeError('service failed')):
            with self.assertRaisesRegex(SystemExit,'Phase 1 stopped: service failed'):
                tool.entrypoint([])
        with patch.object(tool.subprocess,'run',side_effect=subprocess.CalledProcessError(1,['systemctl'])):
            with self.assertRaisesRegex(RuntimeError,'Command failed'):
                tool.run('systemctl','restart',tool.PRODUCER)


if __name__=='__main__':unittest.main()
