#!/usr/bin/env python3

import unittest

from tractor_rpi.communications_degraded_guard_20261029 import (
    CommunicationsDegradedGuard,
    GuardDecision,
    LocalSafetyHealth,
)


def healthy(**overrides):
    values = {name: True for name in LocalSafetyHealth.__dataclass_fields__}
    values.update(overrides)
    return LocalSafetyHealth(**values)


class CommunicationsDegradedGuardTests(unittest.TestCase):
    def test_fresh_phone_is_normal(self):
        guard = CommunicationsDegradedGuard()
        result = guard.evaluate(
            now=10,
            route_progress_m=100,
            phone_link_fresh=True,
            auto_running=True,
            preauthorized=True,
            health=healthy(),
        )
        self.assertEqual(GuardDecision.NORMAL, result.decision)

    def step(self, guard, now, fresh=False, progress=100, **kw):
        return guard.evaluate(now=now, route_progress_m=progress,
            phone_link_fresh=fresh, auto_running=True, preauthorized=True,
            health=healthy(**kw))

    def test_exact_five_second_boundary_and_no_distance_limit(self):
        guard=CommunicationsDegradedGuard()
        self.step(guard,10)
        self.assertEqual(GuardDecision.COMMUNICATIONS_DEGRADED,
                         self.step(guard,14.999,progress=1000).decision)
        expired=self.step(guard,15)
        self.assertEqual(GuardDecision.PAUSE_REQUIRED,expired.decision)
        self.assertIsNone(expired.remaining_m)
        self.assertEqual(GuardDecision.PAUSE_REQUIRED,self.step(guard,16,True).decision)

    def test_reconnect_churn_does_not_renew_incident(self):
        guard=CommunicationsDegradedGuard()
        first=self.step(guard,10)
        self.step(guard,11,True)
        lost=self.step(guard,15)
        self.assertEqual(first.incident_id,lost.incident_id)
        self.assertEqual(GuardDecision.PAUSE_REQUIRED,lost.decision)

    def test_recovered_phone_does_not_stop_at_old_deadline(self):
        guard=CommunicationsDegradedGuard()
        self.step(guard,10)
        self.step(guard,11,True)
        self.assertEqual(GuardDecision.COMMUNICATIONS_DEGRADED,self.step(guard,15,True).decision)
        self.assertEqual(GuardDecision.NORMAL,self.step(guard,16,True).decision)
        self.assertFalse(guard.incident_active)
        self.assertEqual(5,self.step(guard,17).remaining_s)

    def test_every_local_health_check_fails_closed(self):
        for field in LocalSafetyHealth.__dataclass_fields__:
            with self.subTest(field=field):
                guard = CommunicationsDegradedGuard()
                result = guard.evaluate(
                    now=10,
                    route_progress_m=100,
                    phone_link_fresh=False,
                    auto_running=True,
                    preauthorized=True,
                    health=healthy(**{field: False}),
                )
                self.assertEqual(GuardDecision.PAUSE_REQUIRED, result.decision)
                self.assertIn(field, result.reason)

    def test_reset_requires_stopped_physical_pause_and_ack(self):
        guard = CommunicationsDegradedGuard()
        guard.evaluate(
            now=10,
            route_progress_m=100,
            phone_link_fresh=False,
            auto_running=True,
            preauthorized=True,
            health=healthy(),
        )
        with self.assertRaises(RuntimeError):
            guard.reset_after_stopped_pause(
                physical_pause_active=False, stopped=True, operator_acknowledged=True
            )
        guard.reset_after_stopped_pause(
            physical_pause_active=True, stopped=True, operator_acknowledged=True
        )
        self.assertFalse(guard.incident_active)


if __name__ == "__main__":
    unittest.main()
