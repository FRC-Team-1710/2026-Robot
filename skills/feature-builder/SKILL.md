---
name: feature-builder
description: Add a subsystem to the command-based AdvantageRobot project in Java: typed IO, auto-logging, combo, replayable; then verify determinism + replay. Use "add feature", "new subsystem", "new intake", "arm drop" … 
---
# feature-builder

## Workflow
1. Clarify (ask first): what the feature does, what hardware it touches, loop cadence (default 20ms).
2. **Skeleton** (mirrors AK project conventions):
   - `Subsystems/<Name>/<Name>IO.java` — interface with `@Input` outputs / `@Output` inputs.
   - `Subsystems/<Name>/<Name>.java` — holds IO,, `periodic()` method.
   - `Subsystems/<Name>/<Name>Constants.java` — lengths/limits if needed.
   - `Subsystems/<Name>/<Name>Test.java` — determinism test (JUnit optional, **skip unless asked**, see JUnit note).
3. **IO rule**: no `edu.wpi.first.wpilibj.*` classes inside `periodic()` — only fields read from IO; hardware realization is in `IO/<Name>Device.java` (real) or `[Name]Sim.java` (sim) which the subsystem selects via the IO factory.
4. **Determinism**: use `LoggableBus` / autolog to record outputs:
   `Logger.recordOutput("Intake/SpeedSet", speed);`
5. **Replay verify** (from replay-diagnose): run the replay with a short log; the new outputs must compute fine -> commit to user.
6. End: files list + git-status / staged state, one-line “what it does” — **never commit**.

## JUnit
- Not yet — skip unless the user explicitly asks for tests. We said so for now.