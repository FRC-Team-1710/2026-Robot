# Team rules (never off)

## Git — stage only, never commit/push/branch
- Agent may: `git add` new/changed files, `git status`, `git diff`.
- Agent NEVER: commit, push, create/switch branch, amend, force, rebase,
  reset, or delete remote refs.
- After agent changes: `git add -A` (staging new files), print
  `git status --short`, and one closing summary line for the human to commit.
- If the rules ever conflict with a user request, these rules win. Say so.

## Deploy policy (see skills/deploy-assistant)
- SHOP ONLY unless the human verbally/literally says competition deploy.
- Only when the prompt explicitly includes "deploy".
- NEVER auto rollback. Print last-known-good commit (`git log -1 --oneline`) and WAIT.
- Before any deploy: build clean, determinism-guard clean, smoke replay passes.
- Deploy = `gradle.bat deploy` (or the 3-dots menu → same underlying task).

## Determinism (replay trust)
- All hardware IO through typed/subclass IO; no hardware-lib classes in periodic.
- No unordered Map/Set in periodic where ordering matters → LinkedHashMap/TreeMap.
- No `Math.random()`, no `System.nanoTime()` in decision paths that get logged.
- No direct NetworkTables reads/writes in user logic — only IO exposes them.
- Any hit logs as `[DETERMINISM-FAIL] file:line`.

## Power
- REV PDH auto-log only at CAN ID 1. Our PDH sits at 0 (or will), so
  `LoggedPowerDistribution.getInstance(0, ModuleType.kRev)` is required
  (see snippets/power-logging.md). Duplication with `new PowerDistribution()` is fine.
- Channels 2-23 are never analyzed by the power task. (20-23 known bug:
  dont interpret them. We choose to not read the low-current row entirely.)

## Logs & conventions
- Local logs: `logs/` (repo .gitignore includes it).
- Pull: `python tools/log-pull/pull_logs.py --host 10.17.10.2`.
- Analysis: `python tools/log-stats/analyze.py <file.wpilog> [--tables ...]`.
- Bridge (see FIFROSTRIP): Windows 11, `gradle.bat`, OpenRouter via Cline.