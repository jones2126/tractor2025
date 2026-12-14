"""2026-12-11 production entry point for dashboard-launched missions."""

import os
from pathlib import Path

from tractor_rpi.rpi_arbitrator_inputs_20261031 import RpiArbitratorInputCollector
from tractor_rpi.rpi_arbitrator_wire_20261031 import parse_pure_pursuit_safety
from tractor_rpi.rpi_safety_supervisor_20261031 import RpiSafetySupervisor, navigation_advisory
from tractor_rpi.teensy_serial_bridge_rpi_arbitrator_20261104 import TeensySerialBridge
from tractor_rpi.teensy_serial_bridge_rpi_arbitrator_motor_off_20261031 import (
    ArbitratorFeedReceiver,
)


ACTIVE_RUN = Path('/run/tractor-mission-dashboard/active-run')
MOTION_GATE = 'RUN_REVIEWED_ACTIVE_MISSIONS_BLADES_OFF'


class DashboardRunCollector(RpiArbitratorInputCollector):
    def __init__(self, active_run, *, degraded):
        super().__init__(expected_route_sha256=None, degraded_preauthorized=degraded,
                         phone_replaces_nrf_mode_switch=True)
        self.active_run = active_run
        self.run_id = None
        self.assisted_run = False
        self.diagnostic = None

    def refresh_run(self):
        try:
            run_id = self.active_run.read_text(encoding='ascii').strip()
        except (OSError, UnicodeError):
            run_id = ''
        if len(run_id) != 32 or any(c not in '0123456789abcdef' for c in run_id):
            run_id = None
        if run_id != self.run_id:
            self.reset_pursuit_samples()
            self.diagnostic = None
            self.run_id = run_id
            self.assisted_run = False
            if run_id is not None:
                try:
                    self.assisted_run = self.active_run.with_name('active-assisted-run').read_text(
                        encoding='ascii').strip() == run_id
                except (OSError, UnicodeError):
                    pass

    def assisted_pose_modes(self):
        phase1, position = super().assisted_pose_modes()
        return self.assisted_run and phase1, self.assisted_run and position

    def build(self, *, now_monotonic_s):
        self.refresh_run()
        return super().build(now_monotonic_s=now_monotonic_s)

    def pursuit_authorized(self, command, health):
        # Only this run's samples can reach the collector through the receiver.
        return bool(self.run_id and command and health
                    and (not self.assisted_run or all(self.assisted_pose_modes())))


class DashboardRunReceiver(ArbitratorFeedReceiver):
    def __init__(self, active_run, *, degraded):
        super().__init__(None)
        self.collector = DashboardRunCollector(active_run, degraded=degraded)
        self.supervisor = RpiSafetySupervisor(position_heading_handoff=(
            os.environ.get('TRACTOR_POSITION_HEADING_HANDOFF') == '1'))

    def ingest(self, payload, *, now_monotonic_s):
        if isinstance(payload, dict) and payload.get('kind') == 'pure_pursuit_diagnostic':
            with self._lock:
                self.collector.refresh_run()
                reason = payload.get('wait_reason')
                if (self.collector.run_id and payload.get('mission_run_id') == self.collector.run_id
                        and isinstance(reason, str)):
                    self.collector.diagnostic = (now_monotonic_s, reason[:240])
            return
        if not isinstance(payload, dict) or payload.get('kind') != 'pure_pursuit_safety':
            return super().ingest(payload, now_monotonic_s=now_monotonic_s)
        with self._lock:
            self.collector.refresh_run()
            try:
                run_id = self.collector.run_id
                if run_id is None or payload.get('mission_run_id') != run_id:
                    raise ValueError('Pure Pursuit proposal is outside the active dashboard run')
                command, health = parse_pure_pursuit_safety(
                    payload, received_monotonic_s=now_monotonic_s, require_route_hash=False)
                self.collector.ingest_pure_pursuit_command(command)
                self.collector.ingest_pure_pursuit_health(health)
                self.collector.diagnostic = None
                self.accepted_pursuit += 1
                self.last_pursuit_at = now_monotonic_s
            except (TypeError, ValueError) as exc:
                self.rejected += 1
                self.last_rejection_reason = str(exc)


class DashboardRunBridge(TeensySerialBridge):
    def _arbitrator_snapshot(self, now):
        snapshot = super()._arbitrator_snapshot(now)
        with self.arbitrator_feeds._lock:
            diagnostic = self.arbitrator_feeds.collector.diagnostic
        if diagnostic and 0 <= now - diagnostic[0] <= .5 and snapshot.get('requested_mode') == 'AUTO_MPS':
            snapshot['operator_guidance'] = navigation_advisory(diagnostic[1], snapshot['operator_guidance'])
        snapshot['mission_authority'] = 'dashboard_run'
        snapshot['north_assistance_configured'] = (
            os.environ.get('TRACTOR_PHASE1_SUPPORTED_POSE') == '1'
            and os.environ.get('TRACTOR_POSITION_ASSISTANCE') == '1')
        return snapshot


def main():
    if os.environ.get('TRACTOR_MOTION_AUTHORIZATION') != MOTION_GATE:
        raise RuntimeError('motion authorization environment gate is closed')
    degraded = os.environ.get('TRACTOR_COMMUNICATIONS_DEGRADED') == '5S_TIME_ONLY'
    DashboardRunBridge(feeds=DashboardRunReceiver(ACTIVE_RUN, degraded=degraded)).run()


if __name__ == '__main__':
    main()
