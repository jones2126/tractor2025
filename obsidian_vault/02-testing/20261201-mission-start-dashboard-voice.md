# December 1 — corrected operator mission-start sequence

Al clarified the established field workflow after two successful stationary
boundary-enable preflights. The prior written sequence omitted dashboard/voice
and physical transmission-release steps. Those omissions are corrected in
AGENTS.md, current field context and the boundary package checklist.

1. Engine-off setup/calibration/current-session Heading proof and final preflight PASS.
2. Start engine, blades OFF.
3. Start current boundary dashboard; open keyed URL; START VOICE GUIDANCE.
4. MANUAL drive to start with physical transmission engaged.
5. Stop securely, handheld PAUSE, physically disengage transmission.
6. Dashboard Start Mission; keep PAUSE and transmission disengaged while fresh
   preflight runs and the controller starts.
7. Wait for READY FOR GUARDED AUTO with fresh health; failure means remain Pause.
8. Still stopped in PAUSE, physically engage transmission, then select handheld AUTO.

Physical disengagement is the mechanical bypass/release, not a command mode or
JRK-neutral reading. Software cannot verify it. Voice gives guidance and alerts;
it does not command motion. The handheld remains the operator authority.

The existing field tool's `dashboard --boundary-auto` action loads a thin adapter
under its existing tools folder. It reuses the established production dashboard,
map, authenticated Start button and browser speech. Its Start button calls the
current supported-pose starter rather than the frozen launcher/private logger.
No new service, UDP port or recorder. Continuous capture remains independent.

The adapter displays route CTE and heading source and treats missing pose support
as a spoken stop condition. Controller Pause telemetry now includes a read-only
geometric preview so the bridge can receive current geometry/zero-command health
before Auto. Without that, Start readiness could wait for a safety feed that was
only emitted after driving. Preview never changes route progress or commands
movement. Main Auto geometry and authority remain unchanged.

Once otherwise ready and waiting only for operator Pause, the safety transport
reports an active process with a zero proposal; dashboard state stays WAITING.
It does not promote a positive proposal. This avoids an Auto-transition race
without changing the running bridge. 74 targeted tests passed; generated
dashboard JavaScript syntax checked. Field dashboard validation remains pending.

Existing 5-second IMU allowance, assisted cap0.5m/s and RTK-Fixed position gate
remain. Source/firmware startup settings do not need repeating just to start
this dashboard after the already successful stationary activation.
