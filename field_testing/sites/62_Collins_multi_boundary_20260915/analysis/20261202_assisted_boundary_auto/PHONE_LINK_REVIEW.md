# December 2 phone-link performance review

Read-only analysis prepared December 3, 2026. No production settings changed.

Window: 2026-12-02T12:24:56.640-05:00 to 2026-12-02T13:11:35.159-05:00 (46.64 minutes), covering the mission controller and Manual recovery activity. Source: wifi_primary_control_20261202_122212.jsonl. Accepted server commands are the timing authority; browser wall clocks are not subtracted.

14,030 accepted commands; median interval 0.200 s, P95 0.219 s, P99 0.236 s. Five gaps exceeded 0.5 s; 33 exceeded 0.4 s. A command gap measures application delivery, not proven Wi-Fi disconnection.

| Last accepted Eastern | Next accepted Eastern | Gap seconds | Requested mode before / after |
|---|---|---:|---|
| 12:25:47.006 | 12:25:47.883 | 0.877 | pause / pause |
| 12:28:10.744 | 12:28:12.170 | 1.426 | auto / auto |
| 12:59:24.177 | 12:59:25.218 | 1.041 | manual / pause |
| 13:06:16.717 | 13:06:17.314 | 0.597 | manual / pause |
| 13:08:16.308 | 13:08:16.941 | 0.633 | pause / pause |

Only the 12:28 gap began in requested AUTO. Native bridge analysis confirms its actual AUTO stop at 12:28:11.289. Two explicit server phone_freshness_expired events occurred: 12:28:11.278 and 12:59:24.683. The other three command gaps must not be labelled additional server expiry events. Manual has independent client/server stopping behavior.

At 12:28, the browser recorded acknowledgement age 505 ms and a 1000 ms API timeout while visible and reporting online/Wi-Fi. Server reconnection occurred at 12:28:11.904; the next accepted command was 12:28:12.170. Phone stability completed at 12:28:17.371, but bridge Pause remained latched until operator Pause/Auto; actual Auto resumed 12:28:42.200. Root transport cause remains unresolved.

## Historical rollback proposal — superseded by December 3 five-second policy

The installed-source base bridge unit sets TRACTOR_COMMUNICATIONS_DEGRADED=30S_30M. The field activation tool overrides it with DISABLED in /run/systemd/system/tractor-teensy-bridge.service.d/phase1-heading.conf. Restore only that setting to 30S_30M in the field activation generator, retain pose assistance and all independent watchdogs, and validate the resulting runtime setting. Do not use the full phase1 disable action: it also removes assisted pose settings. Apply/restart only when stationary, engine off and handheld Pause, then preflight and verify bridge communications_degraded_preauthorized=true. No change applied by this review.

The existing allowance is sticky: reconnect does not erase the incident; stopped operator-acknowledged Pause resets it. An allowance could prevent an immediate stop only while all joined health checks remain green; this report does not simulate their complete counterfactual trajectory.

December 3 implementation now uses 5S_TIME_ONLY, no distance cutoff. Five continuously healthy seconds clear an unexpired incident; latched stops retain stopped-Pause acknowledgement. The older rollback proposal above explains the original discrepancy, not the current deployment setting.
