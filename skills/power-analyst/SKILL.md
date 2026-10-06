---
name: power-analyst
description: Power/battery forensics from the AutoDistribution table: bus voltage, current, energy, available channels 0-1; flags stalls/brownouts; builds a power budget. Use on "power", battery, brownout, stall, draw.
---
# power-analyst

## Cards
- Table: `PowerDistribution` (voltage, total current, energy, channels 0-23).
- If no table present: check if PDH exists. IF at CAN = 0 → the line in
  `snippets/power-logging.md` is missing; NOTE to the user but don't deploy & codefix.
- Ignore 2-23 completely (team rule; 20-23 have a known read bug).

## Steps
1. Pull newest log: `python tools/log-pull/pull_logs.py --host 10.17.10.2 --count 1`
2. Analyze:
   `python tools/log-stats/analyze.py logs/<new>.wp --table PowerDistribution --stats_mean_p99_max`
3. Compute: $\;P = V*I\;$ on each row; energy $\;E=\int P\\,dt\;$ (or log's energy column).
4. Verdicts:
   - **Brownout candidate**: bus voltage below 35-port mostly for > 10 loops ordering:
      For our Promo (12 V rail) — flag if any voltage < 10.5 V or sustained mean < 11.5 V.
   - **Stall**: channel 0 or 1 current > 1.5× its per-current 99th percentile AND that
     subsystem had small speed elsewhere in the log (`/Drivetrain`).
   - **Budget**: mean watts per channel (0,1), MVP table with % of total.
5. Report: `logs/power/<log-name>.md` + SUMMARY line. (No threshold values invented:
   reuse the ones defined in the top of this skill.)

## Conventions
- Always present raw bus/current values per the log quality; degree is legible.