---
name: determinism-guard
description: Static review of staged/working-tree changes for replay safety (AdvantageKit determinism). Call for any code change that will be replayed. Reports DETERMINISM-FAIL + line ranges.
---
# determinism-guard

## Mission
Read the staged diff (`git diff --cached`) and working-tree changes, flag anything that would break log replay, and return either CLEAN or a list of DETERMINISM-FAIL items with file:line.

## Checklist (scan the whole diff)
1. **IO layering** – hardware calls (`new TalonFX`, `canDevice...`, direct `edu.wpi.wpilib` hardware classes) outside IO/device classes → FAIL.
2. **LoggableBus / typed IO** – data crossing IO boundary must be through the IO subclass; direct NT reads/writes in Logic → FAIL.
3. **Deterministic collections** – HashMap/HashSet inside periodic code where iteration order could matter → FAIL; suggest Linked/Tree.
4. **Randomness** – `Math.random()`/`Random()` constructed outside fixed seed → FAIL.
5. **Time** – `Timer.getFPGATimestamp()` at runtime for decisions (as opposed to logging). Nothing non-deterministic at runtime; e.g. `System.nanoTime()` in logic → FAIL (or only for live-only display must never reach log).
6. **Static mutable state** – static fields mutated during periodic → FAIL.
7. **Network / file reads** at runtime outside IO (e.g., reading from disk in periodic) → FAIL.

## Output
- List: [DETERMINISM-FAIL] file(line): summary
- or: **[DETERMINISM-CLEAR]** if none.
- If you altered nothing but identified risk, do not fix — report and let the user decide (they stage).