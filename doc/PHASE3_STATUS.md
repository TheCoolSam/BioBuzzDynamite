# Ragnar Phase 3: status tracker

Spec: [RAGNAR_PHASE3.md](RAGNAR_PHASE3.md). Branch: `claude/project-thread-9xt3cw`, built on the Phase 2 branch
`claude/project-thread-c5uecz` (e5f88a1). `main` and `competition-dec6-as-run` are untouched.

**Nothing in this file has run on Ragnar.** Levels used below:

| Level | Meaning |
|---|---|
| Compiled | Builds against the real FTC SDK 12.0.0 + Pedro 3.0.2 jars (FTC Dashboard stubbed in the cloud build). |
| Unit | Pure logic checked by a `test/*Scenarios` program. |
| Integration | The production OpMode path (TurretSystem / ScoringSequencer / auto runner) exercised in a scenario. |
| Sim | Checked against a simple simulated mechanism. Not physics-accurate, not field proof. |
| Bench / Field | Run on the robot. **Nothing is at this level.** |

Status: IN PROGRESS (session 1 started Dec 8 2026). Updated at every commit.

## Requirements

(Filled in as each stage lands; see the stage log at the bottom.)

## Stage log

- Stage 0: spec saved, tracker created, branch created from e5f88a1. Baseline: 25 suites, all pass.
