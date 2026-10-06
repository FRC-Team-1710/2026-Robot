---
name: command-common
description: Team constants: Windows gradle.bat task names, Rio address 10.17.10.2, log paths, and analysis commands. Referenced by every other skill.
---

# Team context (shared)

- Win 11. Use `gradle.bat <task>` (never `./gradlew`).
- Cline (VS Code). You have **no GUI access**; use only commands, files, and FTP.

## The tasks you need
| Purpose | Windows command |
|---|---|
| Compile project | `gradle.bat build` |
| Deploy to RoboRio (= 3-dots → Deploy Code) | `gradle.bat deploy` |
| Replay headlessly (hot-iterate) | `gradle.bat replayWatch` |
| Sim + replay via GradleRIO | `gradle.bat simulate` (in REPLAY simMode) |

If any task is missing, read `build.gradle` and adapt; when unsure, ask the user before guessing.

## Rio and logs
- IP: `10.17.10.2`; same WiFi at shop as dev machine.
- Logs live at `/u/logs` (USB stick) and `/home/lvuser/logs` (onboard).
- Fetch with `tools/log-pull/pull_logs.py --host 10.17.10.2 --count N`.
- Analyze with `tools/log-stats/analyze.py --help` for options.

## Git contract
- Never commit/push/branch. Stage only (`git add -A` + status summary) at end.
</details>

</details ></details>

<details>
<summary><b>`skills/determinism-guard/SKILL.md` — full file</b></summary>

```markdown
---
name: determinism-guard
description: Review working tree and staged diff for replay violations (hash collections, nondeterministic time, random, hardware classes outside IO). Returns CLEAN or [DETERMINISM-FAIL] list.
---
# Determinism guard

## Procedure
1. `git diff` (worktree) + `git diff --cached` (staged). If diff is empty but a
   call happens anyway, still validate the current logic (read a few files).
2. For each file that can reach `periodic/robotPeriodic`/`CommandScheduler`
   paths, flag:
   - `HashMap`/`Iterable` over `HashSet` in periodic where order matters.
   - `Math.random()`, `Random()` without fixed seed, use of `Instant.now()`
     /`System.nanoTime()`.
   - Direct calls into hardware classes (`Talon`, `PWM` hand-rolled, JNI
     library calls) from regular logic — they must live behind an IO facade.
   - Direct NetworkTables API (`NetworkTableInstance`, `::getEntry`) in user
     logic.
   - Static mutable fields written during periodic.
3. When replay of structured data is used: confirm inputs are from the log and
   outputs are deterministic (Scheduler uses `CommandGroup` timing, no thread
   races). AK already gives deterministic ordering; flag e.g. `Thread.sleep`
   or `.setTimeout` in logic.

Return:
- `CLEAN` or a numbered list like
  `[DETERMINISM-FAIL] src/main/java/.../Example.java:41 — Map iteration order`
- Do NOT edit code in direct response; report + propose. The user commits.