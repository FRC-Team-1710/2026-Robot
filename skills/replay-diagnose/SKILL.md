---
name: replay-diagnose
description: Verify features with Advantage/other log replay: run a source log through replay, compare Real vs ReplayOutputs, track regressions caused by edits. Entry for any "why did this stop working" or "verify this new feature".
---
# replay-diagnose

## Inputs
- One latest source `.wp` (from `pull_logs.py`, under `logs/`).

## Steps
1. **Prepare source** — pick newest `logs/*.wp`; copy to
   `logs/replay-source.wp` (stable name). No need to find logs on disk beyond this.
2. **Replay mode** — make sure the Robot constructor follows
   `snippets/replay-setup.md`: simulation branch reads via `WPILOGReader`,
   writes via `WPILOGWriter(..._sim)`; `setUseTiming(false)`.
   If `Constants.simMode == REPLAY` is used by the template, set it.
3. **Run** — `gradle.bat replayWatch` (needs AdvantageScope if opened) or
   `gradle.bat simulate` (headless, GUI must be disabled in `build.gradle`).
   Replay tips: a long log (10+ min) may take a while; on a shop machine
   that's okay.
4. **Compare** — parse `_sim` file:
   `python tools/log-parts/analyze.py logs/replay-source_sim.wp --replay-real`
   This prints the diff to `RealOutputs/` table vs `ReplayOutputs/` (deltas,
   RMS, max). Things on the inputs are untouched; only outputs were replayed.
5. **Conclude**
   - Max delta ~ 0 → PASS: replay reproduces exactly.
   - If differences: check whether they are from a *new* feature by design
     (expected new outputs / changed setpoints) vs a divergence bug → classify
     and propose.
6. If user asked "add feature + replay": after the change, re-run and diff
   against the previous baseline to prove it behaves as if on the real robot.