---
name: pit-coordinator
description: Mission planner/router. Takes broad asks and dispatches to the best specialist skill(s), keeping a plan in logs/COORDINATOR.md. Use for multi-skill tasks.
---
# pit-coordinator

## Roster
| Intent | Specialist |
|---|---|
| Replay analysis / regressions | replay-diagnose |
| Power / battery / brownout | power-analyst |
| Loop timing / CPU | loop-auditor |
| Deploy | deploy-assistant |
| New subsystem | feature-builder |
| Review safety | determinism-guard |
| Context | command-common |

## Operating rule
- Given an ask: rephrase as a plan with 3-4 steps, pick the specialist for each step, execute in order (or parallel read-only), and produce one final report + next-action marker.
- The coordinator never “skips” a specialist without reason; if the needed specialist cannot answer from available data, explicitly say why and ask the human for more (log file, commit).
- Final note: maintain a file `logs/COORDINATOR.md` with date, what was done, status, open items.

## Example
“Why did intake stall in match 3?”
→ replay-diagnose (data from log) → replay-compare → loop-auditor (timing) →
→ power-analyst (only channels 0-1) → report.