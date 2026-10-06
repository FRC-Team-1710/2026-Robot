---
name: loop-auditor
description: Main loop time stats (from Performance Data) — p50/p90/p99/max, overlimit counts, live optional. Use on "loop time", "overrun", "CPU", "monitor".
---
# loop-auditor

## The free data (already logged)
- `LoggedRobot/FullCycleMS` — full robotPeriodic time (20 ms target)
- `LoggedRobot/UserCodeMs`, `LoggedRobot/LogPeriodicMS`
- `LoggedRobot/GCTimeMS` + `GCCount`
- `Logger/QueuedCycle` — non-zero = logger can't keep up

## Post-match journey (main)
`python tools/log-stats/analyze.py <file>.wp --perf`
- Outputs p50 / p90 / p99 / max for FullCycleMS, and counts above 20 ms.
- `--compare a.csv b.csv` shows regression after a code change.

## Live (shop)
- AdvantageScope — connect NT (default) → add "Performance Data" line chart
  → watch FullCycleMS. Zero robot code changes needed. (This is the same
  data the extension strips… no extra logging.)

## Decision rules
- p99 ≤ 20 ms + p90 ≤ 20 → OK
- max > 40 ms or p99 > 20 ms → jitter issue: open replay → GC in log →
  search for subsystems that run too long; mention what was dominant.
- Never "fix" without reporting first; user grants.