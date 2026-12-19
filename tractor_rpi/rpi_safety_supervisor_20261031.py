#!/usr/bin/env python3
"""Pure RPi safety arbitrator for phone intent and Pure Pursuit proposals.

This module has no sockets, serial device, service integration, or automatic
startup. It converts already-measured inputs into one safe command decision.
The Teensy adapter remains a separate final transport boundary.
"""

from __future__ import annotations

from dataclasses import asdict, dataclass
from enum import Enum
import math

from tractor_rpi.communications_degraded_guard_20261029 import (
    CommunicationsDegradedGuard,
    GuardDecision,
    GuardResult,
    LocalSafetyHealth,
)
from tractor_rpi.rpi_command_lease_adapter_20261031 import RpiCommandLeaseAdapter
from tractor_rpi.position_model import ASSISTED_LIMIT_S, ASSISTED_SPEED_MPS, position_heading_valid
from tractor_rpi.rpi_command_lease_protocol_20261031 import (
    MAX_AUTO_SPEED_MPS,
    RpiCommandMode,
)


class SupervisorState(str, Enum):
    PAUSE = "PAUSE"
    MANUAL = "MANUAL"
    AUTO = "AUTO"
    COMMUNICATIONS_DEGRADED = "COMMUNICATIONS_DEGRADED"
    PAUSE_LATCHED = "PAUSE_LATCHED"
    ESTOP_LATCHED = "ESTOP_LATCHED"


@dataclass(frozen=True)
class SupervisorInputs:
    now_monotonic_s: float
    requested_mode: RpiCommandMode
    phone_link_fresh: bool
    communications_degraded_preauthorized: bool
    auto_running: bool
    manual_drive_percent: float
    manual_steering: float
    pure_pursuit_speed_mps: float
    pure_pursuit_steering: float
    route_progress_m: float
    local_travel_m: float
    health: LocalSafetyHealth
    additional_local_faults: tuple[str, ...] = ()
    phase1_enabled: bool = False
    position_assistance_enabled: bool = False  # 2026-12-01 explicit Phase 2 opt-in
    navigation: dict | None = None


@dataclass(frozen=True)
class SupervisorDecision:
    state: SupervisorState
    mode: RpiCommandMode
    drive: float
    steering: float
    reason: str
    guard: GuardResult | None


def operator_guidance(inputs, decision, pursuit=None):
    """2026-12-01 action-first advisory; never changes an output decision."""
    if decision.mode==RpiCommandMode.ESTOP: return decision.reason
    if not inputs.phase1_enabled:
        if inputs.requested_mode == RpiCommandMode.AUTO_MPS and pursuit:
            return navigation_advisory(pursuit.wait_reason, decision.reason)
        return decision.reason
    if not inputs.phone_link_fresh: return 'Phone link stale. Remain stopped; restore connection.'
    # Preserve actionable actuator/lease/other failures instead of hiding them
    # behind a navigation advisory.
    non_pose=[k for k,v in asdict(inputs.health).items() if not v and k not in
              ('gps_fresh','rtk_fixed','heading_valid_fixed','inside_route_corridor',
               'pure_pursuit_command_fresh','controller_telemetry_fresh')]
    if inputs.additional_local_faults or non_pose:
        return decision.reason
    nav=inputs.navigation
    if inputs.requested_mode==RpiCommandMode.MANUAL_PERCENT:
        if decision.mode!=RpiCommandMode.MANUAL_PERCENT:return decision.reason
        if not nav or not nav.get('supported'):
            return 'MANUAL control. AUTO unavailable: '+str(nav.get('reason','no fresh pose') if nav else 'no fresh pose')
        if not pursuit or pursuit.reacquire_state!='BLOCKED':
            return 'MANUAL control. Stop and select PAUSE; check AUTO readiness before resuming.'
    if nav is None: return 'Remain in PAUSE. No fresh position-service statement.'
    if not nav.get('supported'):
        degradation = degraded_sources(nav)
        if nav.get('reason')=='assistance_expired':
            return f'{degradation} Assistance expired. Remain in PAUSE.'
        if nav.get('reason')=='position_heading_unavailable':
            return 'Position-derived heading unavailable. Remain in PAUSE until F9P heading recovers.'
        return f'{degradation} Remain in PAUSE until navigation recovers.'
    if pursuit and pursuit.reacquire_state=='BLOCKED':
        g=pursuit.resume_guidance
        if g:
            return (f"AUTO blocked. Resume point {g['distance_m']:.1f} m away, bearing {g['bearing_deg']:.0f} deg; "
                    f"face {g['face_deg']:.0f} deg. Reposition in MANUAL; inspect path.")
        return 'AUTO resume blocked. No unambiguous resume point; use MANUAL or end mission.'
    if pursuit and pursuit.wait_reason.startswith('GPS/heading stable'):
        return 'Remain in PAUSE. Sensors recovered; checking stability. '+pursuit.wait_reason
    assisted=nav.get('position_assisted') or nav.get('heading_assisted')
    if assisted:
        if nav.get('heading_source') == 'LAT_LON_DERIVED' and decision.mode == RpiCommandMode.AUTO_MPS:
            return 'AUTO assisted: Position-derived heading. Speed capped at 0.5 m/s.'
        source='/'.join(s for s,k in (('encoder position','position_assisted'),('IMU heading','heading_assisted')) if nav.get(k))
        elapsed=nav.get('assisted_elapsed_s') or 0.
        if decision.mode==RpiCommandMode.AUTO_MPS:
            return f'AUTO assisted: {degraded_sources(nav)} Using {source}, {elapsed:.1f}/5 s.'
        return f'Remain in PAUSE. {source}, {elapsed:.1f}/5 s; wait for confirmed GNSS to resume.'
    if inputs.auto_running and inputs.health.inside_route_corridor:
        if decision.mode==RpiCommandMode.AUTO_MPS:return 'AUTO running; position and heading confirmed.'
        return 'Ready to resume. Select PAUSE, then AUTO; inspect path first.'
    return 'Remain in PAUSE. Waiting for mission readiness. '+(pursuit.wait_reason if pursuit else '')


def degraded_sources(nav):
    if nav.get('heading_confirmed') is False and nav.get('position_confirmed') is False:
        return 'GNSS heading and GPS fix degraded.'
    if nav.get('heading_confirmed') is False:
        return 'GNSS heading degraded.'
    if nav.get('position_confirmed') is False:
        return 'GPS fix degraded.'
    return 'Navigation unavailable.'


def navigation_advisory(wait_reason, fallback):
    if not fallback.startswith(('local safety check failed: pure_pursuit_command_fresh',
                                'local safety check failed: gps_fresh',
                                'local safety check failed: rtk_fixed',
                                'local safety check failed: heading_valid_fixed',
                                'Auto requested while mission is not running')):
        return fallback
    if wait_reason.startswith('fix_quality='):
        return 'GPS fix degraded. Remain in PAUSE until it recovers.'
    if wait_reason.startswith(('headValid=False', 'heading carrier', 'heading accuracy', 'heading baseline')):
        return 'GNSS heading degraded. Remain in PAUSE until it recovers.'
    if wait_reason.startswith('stale or no GPS'):
        return 'GPS feed unavailable. Remain in PAUSE until it recovers.'
    return fallback


ALWAYS_REQUIRED_HEALTH = (
    "physical_pause_released",
    "physical_estop_released",
    "teensy_status_fresh",
    "teensy_command_watchdog_healthy",
)

AUTO_REQUIRED_HEALTH = ALWAYS_REQUIRED_HEALTH + (
    "pure_pursuit_command_fresh",
    "controller_telemetry_fresh",
    "gps_fresh",
    "rtk_fixed",
    "heading_valid_fixed",
    "route_defined",
    "inside_route_corridor",
    "speed_within_limit",
)


class RpiSafetySupervisor:
    """Own the sole RPi decision before the generic Teensy adapter."""

    def __init__(self, *, max_seconds: float = 5.0, position_heading_handoff: bool = False):
        self.guard = CommunicationsDegradedGuard(max_seconds)
        self._pause_latched_reason: str | None = None
        self.position_heading_handoff = position_heading_handoff
        self._position_heading_requires_recovery = False
        self._position_heading_in_use = False

    @staticmethod
    def _pause(
        state: SupervisorState,
        reason: str,
        guard: GuardResult | None = None,
    ) -> SupervisorDecision:
        return SupervisorDecision(
            state=state,
            mode=RpiCommandMode.PAUSE,
            drive=0.0,
            steering=0.0,
            reason=reason,
            guard=guard,
        )

    @staticmethod
    def _failed_health(health: LocalSafetyHealth, required: tuple[str, ...]) -> list[str]:
        return [name for name in required if not getattr(health, name)]

    @staticmethod
    def _finite_inputs(inputs: SupervisorInputs) -> bool:
        return all(
            math.isfinite(value)
            for value in (
                inputs.now_monotonic_s,
                inputs.manual_drive_percent,
                inputs.manual_steering,
                inputs.pure_pursuit_speed_mps,
                inputs.pure_pursuit_steering,
                inputs.route_progress_m,
                inputs.local_travel_m,
            )
        )

    def evaluate(self, inputs: SupervisorInputs) -> SupervisorDecision:
        # E-stop always wins, including over an existing software Pause latch.
        if inputs.requested_mode == RpiCommandMode.ESTOP:
            return SupervisorDecision(
                SupervisorState.ESTOP_LATCHED,
                RpiCommandMode.ESTOP,
                0.0,
                0.0,
                "operator requested E-stop",
                None,
            )
        # The phone server emits RESET_PAUSE only after its guarded reset
        # gesture. This clears the Teensy relay but never grants motion.
        if inputs.requested_mode == RpiCommandMode.RESET_PAUSE:
            return SupervisorDecision(
                SupervisorState.PAUSE,
                RpiCommandMode.RESET_PAUSE,
                0.0,
                0.0,
                "guarded E-stop reset; remain in Pause",
                None,
            )
        nav = inputs.navigation
        pose_now = nav.get('pose_read_monotonic_s', inputs.now_monotonic_s) if nav else inputs.now_monotonic_s
        if (inputs.phase1_enabled and nav and nav.get('heading_confirmed') is True
                and isinstance(nav.get('monotonic_s'), (int, float))
                and 0 <= pose_now - nav['monotonic_s'] <= .25):
            self._position_heading_requires_recovery = False
            self._position_heading_in_use = False
        if (inputs.phase1_enabled and self._position_heading_in_use
                and (not nav or not position_heading_valid(nav, pose_now))):
            self._position_heading_requires_recovery = True
        if self._pause_latched_reason:
            return self._pause(
                SupervisorState.PAUSE_LATCHED,
                self._pause_latched_reason,
            )

        if not isinstance(inputs.requested_mode, RpiCommandMode):
            self._pause_latched_reason = "invalid requested mode"
            return self._pause(SupervisorState.PAUSE_LATCHED, self._pause_latched_reason)
        if not self._finite_inputs(inputs):
            self._pause_latched_reason = "non-finite RPi supervisor input"
            return self._pause(SupervisorState.PAUSE_LATCHED, self._pause_latched_reason)

        if inputs.additional_local_faults:
            self._pause_latched_reason = (
                "local safety check failed: "
                + ", ".join(inputs.additional_local_faults)
            )
            return self._pause(SupervisorState.PAUSE_LATCHED, self._pause_latched_reason)

        if inputs.requested_mode == RpiCommandMode.PAUSE:
            return self._pause(SupervisorState.PAUSE, "operator requested Pause")

        if inputs.phase1_enabled and inputs.requested_mode == RpiCommandMode.AUTO_MPS:
            valid = bool(nav and nav.get('supported') is True
                         and ((nav.get('position_confirmed') is True and nav.get('position_assisted') is False)
                              or (inputs.position_assistance_enabled
                                  and nav.get('position_assistance_enabled') is True
                                  and nav.get('position_assisted') is True
                                  and nav.get('position_confirmed') is False))
                         and isinstance(nav.get('monotonic_s'), (int, float))
                         and 0 <= pose_now-nav['monotonic_s'] <= .25)
            if valid and (nav.get('heading_assisted') or nav.get('position_assisted')):
                since = nav.get('assisted_since')
                handoff = self.position_heading_handoff and nav.get('position_heading_enabled') is True
                if handoff and not nav.get('position_assisted'):
                    since = nav.get('heading_loss_since')
                valid = (isinstance(since, (int, float)) and not isinstance(since, bool)
                         and math.isfinite(since)
                         and 0 <= pose_now-since)
                if valid and nav.get('heading_source') == 'LAT_LON_DERIVED':
                    valid = (handoff
                             and pose_now-since >= ASSISTED_LIMIT_S
                             and nav.get('position_heading_requires_recovery') is False
                             and position_heading_valid(nav, pose_now)
                             and nav.get('heading_deg') == nav['position_heading']['heading_deg'])
                elif valid:
                    valid = pose_now-since < ASSISTED_LIMIT_S
            if (self.position_heading_handoff and nav and nav.get('position_heading_enabled') is True
                    and nav.get('reason') == 'position_heading_unavailable'):
                self._position_heading_requires_recovery = True
            if self._position_heading_requires_recovery:
                self._pause_latched_reason = 'Position-derived heading unavailable. Wait for F9P heading to recover.'
                return self._pause(SupervisorState.PAUSE_LATCHED, self._pause_latched_reason)
            if not valid:
                self._pause_latched_reason = 'Pose unavailable: '+str(nav.get('reason','stale statement') if nav else 'missing/stale statement')
                return self._pause(SupervisorState.PAUSE_LATCHED, self._pause_latched_reason)

        required = (
            ALWAYS_REQUIRED_HEALTH
            if inputs.requested_mode == RpiCommandMode.MANUAL_PERCENT
            else AUTO_REQUIRED_HEALTH
        )
        failed = self._failed_health(inputs.health, required)
        if failed:
            self._pause_latched_reason = "local safety check failed: " + ", ".join(failed)
            return self._pause(SupervisorState.PAUSE_LATCHED, self._pause_latched_reason)

        if inputs.requested_mode == RpiCommandMode.MANUAL_PERCENT:
            if not inputs.phone_link_fresh:
                self._pause_latched_reason = "phone link stale in Manual"
                return self._pause(SupervisorState.PAUSE_LATCHED, self._pause_latched_reason)
            if not -100.0 <= inputs.manual_drive_percent <= 100.0:
                self._pause_latched_reason = "Manual drive outside -100..100 percent"
                return self._pause(SupervisorState.PAUSE_LATCHED, self._pause_latched_reason)
            if not -1.0 <= inputs.manual_steering <= 1.0:
                self._pause_latched_reason = "Manual steering outside -1..1"
                return self._pause(SupervisorState.PAUSE_LATCHED, self._pause_latched_reason)
            return SupervisorDecision(
                SupervisorState.MANUAL,
                RpiCommandMode.MANUAL_PERCENT,
                inputs.manual_drive_percent,
                inputs.manual_steering,
                "fresh phone Manual command and local safety checks healthy",
                None,
            )

        if not inputs.auto_running:
            self._pause_latched_reason = "Auto requested while mission is not running"
            return self._pause(SupervisorState.PAUSE_LATCHED, self._pause_latched_reason)
        if not 0.0 <= inputs.pure_pursuit_speed_mps <= MAX_AUTO_SPEED_MPS:
            self._pause_latched_reason = (
                f"Pure Pursuit speed outside 0..{MAX_AUTO_SPEED_MPS} m/s"
            )
            return self._pause(SupervisorState.PAUSE_LATCHED, self._pause_latched_reason)
        if not -1.0 <= inputs.pure_pursuit_steering <= 1.0:
            self._pause_latched_reason = "Pure Pursuit steering outside -1..1"
            return self._pause(SupervisorState.PAUSE_LATCHED, self._pause_latched_reason)

        guard = self.guard.evaluate(
            now=inputs.now_monotonic_s,
            route_progress_m=inputs.route_progress_m,
            local_travel_m=inputs.local_travel_m,
            phone_link_fresh=inputs.phone_link_fresh,
            auto_running=True,
            preauthorized=inputs.communications_degraded_preauthorized,
            health=inputs.health,
        )
        if guard.decision == GuardDecision.PAUSE_REQUIRED:
            return self._pause(SupervisorState.PAUSE_LATCHED, guard.reason, guard)
        state = (
            SupervisorState.COMMUNICATIONS_DEGRADED
            if guard.decision == GuardDecision.COMMUNICATIONS_DEGRADED
            else SupervisorState.AUTO
        )
        self._position_heading_in_use = bool(inputs.phase1_enabled and inputs.navigation
                                             and inputs.navigation.get('heading_source') == 'LAT_LON_DERIVED')
        return SupervisorDecision(
            state=state,
            mode=RpiCommandMode.AUTO_MPS,
            drive=(min(ASSISTED_SPEED_MPS,inputs.pure_pursuit_speed_mps) if inputs.phase1_enabled
                   and inputs.navigation and (inputs.navigation.get('heading_assisted') or inputs.navigation.get('position_assisted'))
                   and inputs.pure_pursuit_speed_mps > 0 else inputs.pure_pursuit_speed_mps),
            steering=inputs.pure_pursuit_steering,
            reason=guard.reason,
            guard=guard,
        )

    def reset_after_stopped_pause(
        self,
        *,
        physical_pause_active: bool,
        stopped: bool,
        operator_acknowledged: bool,
    ) -> None:
        self.guard.reset_after_stopped_pause(
            physical_pause_active=physical_pause_active,
            stopped=stopped,
            operator_acknowledged=operator_acknowledged,
        )
        self._pause_latched_reason = None


def transmit_decision_once(
    adapter: RpiCommandLeaseAdapter,
    decision: SupervisorDecision,
) -> bytes:
    """Send one decision; cadence and telemetry acknowledgement remain external."""
    if decision.mode == RpiCommandMode.PAUSE:
        return adapter.send_pause()
    if decision.mode == RpiCommandMode.MANUAL_PERCENT:
        return adapter.send_manual(decision.drive, decision.steering)
    if decision.mode == RpiCommandMode.AUTO_MPS:
        return adapter.send_auto(decision.drive, decision.steering)
    if decision.mode == RpiCommandMode.ESTOP:
        return adapter.send_estop()
    if decision.mode == RpiCommandMode.RESET_PAUSE:
        return adapter.send_reset_pause()
    raise RuntimeError("unsupported supervisor decision mode")
