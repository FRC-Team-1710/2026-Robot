---
name: deploy-assistant
description: Shop deploy then verify: compile, deterministic, replay smoke, deploy gated by explicit GO, boot-verify, NO rollback. Never deploy without "deploy".
---
# deploy-assistant

## Gate
- Requires the word "deploy" in this task’s prompt, plus your explicit GO.
- Shop only by our rules: during competition, no deploy without the human lead saying "deploy (comp)" explicitly.
- Never commit/push/branch. Never auto-rollback.

## Sequence
1. **Diff review** (`git diff --cached`, then run determinism-guard).
2. **Build**: `gradle.bat build`. On failure: report errors, stop.
3. **Smoke replay**: headless replay of the newest log (see replay-diagnose) to make sure init/boot doesn't crash.
4. **Present & wait for GO**:
   “Deploying: N commit-staged file(s) (list). Build PASS, replay smoke PASS. Type GO to flash the roboRIO.”
5. On GO → `gradle.bat deploy`; wait for it to finish without error.
6. **Boot verify**: `pull_logs.py` grabs any new .wp; run `loop-auditor`; p99 of FullCycle < 35 ms and
   no exception stack in verbose; then `BOOT-OK`.
7. On BOOT-FAIL: do **not** roll back. Report:
   - symptoms / anything the Rio got the file
   - last-known-good commit from `git log -1 --format=%h %s HEAD~1` etc.
   - proposed next (revert manually / new fix); wait for user.
8. If user wants “deploy → monitor → change → repeat”: iterate the loop with
   GO at the top of each deploy.

## Guardrails in code
- Ensure `gradle.bat deploy` runs on `10.17.10.2` when Rio is powered; if the
  deploy hangs > 5 min, STOP and ask.
- Never leave the robot in a boot loop state without reverting a staged to the user.