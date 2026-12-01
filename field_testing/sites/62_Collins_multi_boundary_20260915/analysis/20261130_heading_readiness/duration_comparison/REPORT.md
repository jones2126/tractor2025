# Heading degradation duration comparison — November 30, 2026

Previous driving test was November 28, not November 29. Selected windows include intervening stops but exclude startup/settling and the later parked software mask on November 28.

| Test date | Eastern window | Completed events | Median s | P95 s | Maximum s | Incomplete events |
|---|---|---:|---:|---:|---:|---:|
| 2026-11-28 | 13:29:21–13:37:42 | 22 | 1.00 | 2.60 | 3.40 | 0 |
| 2026-11-30 | 14:27:40–14:39:44 | 7 | 1.25 | 2.65 | 2.65 | 1 |

An event is consecutive recorded pose snapshots with `pose.quality.heading_healthy == false`; recovery is the first healthy snapshot. Duration uses source monotonic time. RTK position loss alone does not count as heading degradation. These checks include heading freshness, carrier/validity flags, accuracy and baseline, not just carrier status. Sampling resolution is approximately 50 ms. No debounce or merging across brief recoveries. Each completed event has equal weight; P95 uses nearest rank. With these small counts P95 is near the observed maximum (equal to it for November 30), not a confident upper bound on future outages.

Incomplete events are excluded from median/P95 rather than assigned their partial duration. November 30 has a heading loss beginning 14:38:06.333 which remains unhealthy at 14:39:44: at least 97.67 seconds within this window. It also involves unhealthy RTK position and must not be hidden by the short completed-event statistics. See comparison.json for all event boundaries and RTK health.
