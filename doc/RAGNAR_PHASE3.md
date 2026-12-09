# PROJECT RAGNAR — Dynamite Social Club 9225
## Phase 3: competition reliability, predictive targeting, joint shot optimization and unified AutoTune

Repository: `TheCoolSam/BioBuzzDynamite`  
Last reviewed branch: `claude/project-thread-c5uecz`  
Last reviewed commit: `e5f88a1b95f256555a9d8c82fe952d8cccfa379f`

## 1. Execution contract

Inspect the latest branches and reconcile newer work before editing. Create a development branch from the most complete appropriate implementation; preserve main and competition backups. Extend the existing architecture rather than rewriting it. Work in independently buildable stages, with competition-safe defaults and feature flags for unvalidated capabilities. Implement, test, commit and document real changes, not merely a plan. Maintain `doc/PHASE3_STATUS.md` with requirement IDs, implementation status, tests, blockers, measurements needed and next steps. Never merge automatically or fabricate hardware measurements, successful tests, or performance. Distinguish compile, unit test, integration test, simulation, bench and field validation. Prioritize reliability before sophistication; preserve manual and degraded operation. One owner per actuator; shared production systems in Match TeleOp and both autos.

## 2. Hardware and non-negotiable requirements

- Mecanum; **robot-centric driving**, not field-centric by default. Driver controls chassis rotation; shoot button alone never authorizes chassis assistance.
- ONE physical flywheel; verify installed motor count. Preserve working PIDF unless measurements justify changes. Previously the unloaded flywheel reached speed; preload contact and transfer dead spot prevented scoring.
- Axon MAX MK2, 80T pinion, 200T ring, 2.5:1 reduction, fixed servo mount/top plate. CR firmware conversion by team. Target **-120° to +120° usable turret travel (240° total, 600° shaft travel)**. Not unlimited rotation. With existing 8° margin each side, require safe physical ±128° for full usable range; measure clearance, cable drag/twist and braking, reduce range if necessary. Never traverse prohibited rear sector.
- Optional AndyMark hex bore encoder OR Axon fourth-wire feedback; positional fallback. Verify exact model, wiring and SDK compatibility; no assumed hardware capabilities. No mandatory extra homing sensor.
- Upside-down turret-mounted Limelight 3A, Pinpoint, adjustable hood and compression, color sensor, pivoting intake, independent intake/transfer, PS5 controllers. Ground collection only; no flower collection yet.
- Two GripForce Geckos in transfer replaced with much larger goBILDA intake wheels; drill testing suggests dead spot resolved, but actual motor testing pending. Support explicit `INTEGRATED_TRANSFER` and `DEDICATED_FEEDER` (optional DC motor). Prefer integrated if validated; never silently switch upon disconnection. Current motors ~312 RPM; proposed 1150 intake/435 transfer are optional, not defaults.

## 3. Existing code to audit and consolidate

Inspect `BioBuzzMatchTeleOp`, `BioBuzzSimpleAuto`, `TurretSystem`, `TurretSetup`, `CrTurretController`, `TurretAimSolver`, `AxonMultiTurnFeedback`, `AbsoluteEncoderFeedback`, `FeedbackCrossCheck`, `CrTurretSetupOpMode`, `HiveTargeting`, `HiveCalibration`, `HiveTagMap`, `CameraGeometry`, `PoseHistory`, `FrameDeduper`, `ScoringSequencer`, `CompressionController`, `MechanismProfiles`, `JamMonitor`, `MovingShot`, `MotionShotSolver`, `ShotTable`, `ShotLog`, `ShotTrim`, `FlywheelPair`, `SimpleAutoRunner`, `PedroFactory`, `PedroConstants` and existing inventory/estimation/tuning classes. Reuse working code; consolidate overlapping solvers, not a third disconnected implementation. Ensure actual registered competition modes use new logic.

## P0 — Competition reliability

### R01. Feedback and turret safety

Common feedback: measured angle/velocity, timestamp, validity, reference, uncertainty, source and fault. Explicit backend configuration; no silent switching.
- AndyMark: verify actual documented voltage, interface, resolution, mechanical ratio and coupling. Support analog absolute, quadrature incremental, combined if supported. Prefer direct output absolute at 1:1 for startup; incremental needs reference. Calibrate analog/quadrature signs independently. Reject invalid electrical readings BEFORE wrap. Verify unique absolute angle across full safe interval.
- Axon: verify fourth-wire behavior in CR firmware, calibrate voltage transfer, unwrap shaft turns; 360° shaft = 144° turret. Deliberate manual center confirmation at INIT. Check sample intervals, measured maximum speed, impossible jumps, frozen/disconnected readings and rollover ambiguity; latch reference loss. Optional vision reference only if independently validated and uniquely resolves aliasing. No automatic assumption of zero.
- Positional fallback: accurately report reduced travel; do not fake larger travel with software scaling.
- Cross-check only if independently calibrated; discrepancies warn/fault, never silently reset. Fix `confirmCentre()`/button so absolute backend cannot accidentally zero its quadrature reference; guard manual reference against moving/noncentered turret. Ensure encoder-only port configured correctly.
- All production callers use actual angle. Invalid feedback disables unsafe CR movement/PWM, not blind centering; actuator absent, stall or calibration invalid must block automatic aim/shots. Safely recover e-stop/PWM/fault state. Bound final power AFTER neutral/friction compensation. Use measured position/velocity, uncertainty and braking for stopping protection (not only profile position). Enforce limits even in setup. Reject malformed calibration, invalidate changed hardware, do not mark faulted controller as aimed. Keep physical and operational limits distinct.

### R02. Driver controls

Default robot-centric translation and rotation; no automatic chassis rotation from R1. Optional dedicated held assist modifier, explicit authorization, smooth bounded rotation, immediate right-stick override/cancel; avoid rotation during aggressive translation. Preserve driver translation. Optional heading hold/stabilization, precision mode, joystick shaping, deadband, acceleration limits, battery compensation and saved driver preferences, all yielding immediately to driver intent. In auto allow coordinated heading adjustment via one drivetrain owner; no follower/aim controller conflict.

Preserve familiar mappings where feasible: sticks drive/turn; R2 collect; R1 auto shoot; L2 reverse; L1 precision; Square deliberate manual shot; Triangle pre-spin; Circle cancel/off; separate assist modifier. Document changes. Driver 2 optional (manual turret, nudges, hood, shot labels). Rate-limited configurable PS5 rumble: ready, release evidence, approaching limit, reacquired, vision lost, jam/fault; not falsely confirmed score. Simple telemetry: why shot blocked and how to recover.

### R03. Ball path, flywheel and shared scoring

Explicit transfer architectures with independent power, direction, gearing, slew and jam parameters. State model: empty/collecting/in transit/staged/identified/prepared/ready/committed/released probable/exit confirmed/unknown/jam/fault. Actual sensor position and timing calibration; inventory uncertainty, known preload count and manual reconciliation. A shoot request is not proof of ball possession; stage sensor is not necessarily exit sensor. Never silently default unknown ball to pollen for automatic compression. Manual type selection and degraded manual shooting allowed with essential mechanical protection. Prevent overfill/double feeds where sensing permits. Bounded current/velocity/timing-based jam recovery; no indefinite reversal. Keep integrated transfer functional if feeder absent by design, not accidental fault.

Preserve existing flywheel PIDF and verify actual motor mapping. Isolate preload from flywheel before spin-up; validate any reverse pulse physically. Stable RPM gate, battery-aware feedforward only if justified, recovery, thermal/electrical protection where available. Do not falsely flag repeated quantized steady RPM as frozen; use time- and command-aware checks. Distinguish RPM dip from setpoint change, sag, stall or sensor fault.

`ScoringSequencer` must own all ball-path commands and shared readiness. Require known ball/staging, stable RPM, correct ball-specific compression/hood, valid reachable aim, alliance/HIVE state, trajectory confidence and no fault. Freeze coherent shot identity/settings at commitment; continuously validate before commitment, handle irreversible ball safely. Calibrate FEED_ONE/CONFIRM_EXIT; stop advancing following ball, avoid prolonged feed after stage clear. Distinguish feed command, stage clear, RPM dip, likely release, confirmed exit and observed score. Timeout alone is not confirmation; RPM dip is not a score. Fix current no-sensor assumed ball and false release count. E-stop must override everything including backoff/eject/jam; cancel stops new feeds. Manual fallback may bypass vision but not essential safety. No uncalibrated/missing hood or compression auto-ready.

Compression: separate pollen/nectar measured gaps, loading/shoot positions, safe travel, actual feedback if supported or conservative calibrated settling time. Handle interrupted servo motion, latch ball type and settings throughout shot; report estimated vs measured readiness. Verify hood/comp commands match current plan. Use actual stage/release timing to support next ball safely.

### R04. Basic autonomous and fault domains

Keep `Leave + Park` independent of vision/shooter/turret where possible; `Preload + Park` known preload count, safe isolation, early spin-up, correct alliance/start pose, aim, shared scoring, skip uncertain shots and park. No extra pickup until validated possession; no flower collection. Use actual wall-clock deadline. Preserve unrelated safe manual drive on vision/launcher fault. Explicit fault domains and recovery; safe stop of affected mechanisms, invalidate dependent behavior; no silent unsafe fault clearing. Fix INIT preload instructions.

## P1 — Predictive targeting and turret performance

### R05. Persistent HIVE world model

Separate fixed physical HIVE location (match-long memory), current upward CELL state (can become stale), exact opening (changes on tip). Fuse Pinpoint pose/velocity/heading, measured turret pose, camera extrinsics and capture timestamps in consistent coordinates; robust estimator/covariance or equivalent, outlier rejection. Use official field prior only with validated initial pose. Reset/transform memory on localization reset. Account for turret pivot and camera offsets. During occlusion continue relative-bearing tracking using Pinpoint; uncertainty grows. Preserve structure location but invalidate stale orientation/opening for shooting. Reacquire predicted direction, no unrestricted blind sweep. Bearing = atan2(target-pivot) minus chassis heading, consistently transformed. Never equate remembered HIVE with permission to fire.

### R06. Correct AprilTags, orientation and stable aim

Verify current FIRST geometry and mapping (red far 30–33, red audience 34–37, blue audience 38–41, blue far 42–45). Reject unknown alliance in competition, opponent/unrelated tags, stale/invalid/implausible poses. Full upside-down camera 3D transform, verify SDK axes/rotations. Use actual capture-time robot/turret pose; missing history must not masquerade as compensated tracking. Deduplicate authoritative frame IDs/timestamps; repeated loops not independent samples.

Use single-tag orientation where supported, multi-tag plane/pose fusion, relative CELL heights, known rigid geometry and historical confidence. Do not require both cells or 3 tags if individual pose suffices. Map each tag rigidly to actual scoring opening, not raw TX average or unknown partial cluster centroid. Prevent target jumps when tags appear/disappear; invalidate geometry when HIVE tips. States FAR_UP/AUDIENCE_UP/TIPPING/UNKNOWN; inhibit automatic feed immediately on credible tip/conflict, use fresh frames/hysteresis to confirm new orientation, reacquire opening before resuming. Do not let old votes mask contradictory evidence. Detect partner tips through observed physical state, not communication or unsupported inference of who scored.

### R07. Blind-sector planner and predictive unwind

Maintain continuous unwrapped target bearing across ±180° representation; physical turret commands stay in bounded ±120° interval. States TRACKING/PREDICTIVE_TRACKING/APPROACHING_LIMIT/LIMIT_HOLD/UNWIND_PREPARE/UNWINDING/REACQUIRING/MANUAL/FAULT. When unreachable, hold safe endpoint/planned angle, preserve HIVE bearing, block shooting; chassis remains driver-controlled. When driver turns enough to make opposite side reachable, travel THROUGH ZERO within safe interval, never across rear sector; reacquire correct opening and validate before fire. E.g. +120 to -110 requires -230° physical path.

Use measured chassis angular velocity/acceleration and bounded horizon to anticipate opposite-side reachability; begin early unwind only with adequate confidence and predicted benefit. Cost considers reacquisition time, travel, driver direction, braking, scoring opportunity and uncertainty. Hysteresis, dwell, side latch, reversal detection and cancellation prevent oscillations; crossing numerical ±180 alone is not reason to unwind. Replan safely if driver reverses, inhibit uncertain shots.

### R08. High-performance turret controller

Extend existing CR profile/PD/PID; velocity/acceleration feedforward, friction/neutral compensation, damping, anti-windup where applicable, adaptive large/small motion, calibrated asymmetric response/backlash, stall and braking. Counter-rotate against chassis yaw immediately, also account for changing bearing due to translation; vision corrects residual error, not sole motion input. Use measured actual dynamics and target derivatives, conservative fallback on uncertain localization. Aim fast without chatter/overshoot; never exceed reachable angles. Test loaded response, not merely theoretical speed.

## P2 — Accuracy and calibration

### R09. Unified Dynamite AutoTune and configuration

Guided Quick Tune, Full Tune, per-subsystem setup, verification-only, read-only diagnostics, backup/export/restore, comparison. Reuse current Setup OpModes and supported Dashboard/DS interfaces. Hardware discovery; identify invalid/missing calibration and give exact corrective instructions. Versioned validated persistent configs, recoverable/atomic writes, last-known-good rollback, competition lock. Dependency graph: transfer wheels/gearing -> staging/release timing and moving shots; turret gearing/backend -> ratio/reference/dynamics; camera mounting -> extrinsics/target calibration; compression/flywheel geometry -> shot surfaces/flight; odometry changes -> localization/motion/auto. Invalidate only affected data, record hardware revision and operator confirmation. Compare old/new profiles under controlled conditions with sample sizes, accuracy, repeatability, overshoot, settling, throughput, faults; propose/approve/rollback, never automatically replace trusted config with experiment.

### R10. Turret AutoTune (Setup 4b/4c)

Operator confirms physical safe range and feedback before motion. Supervised low-power bounded experiments; emergency stop always works. Measure neutral, breakaway/deadband, both direction power-speed maps, loaded max velocity, acceleration/braking, stopping distance, lag, backlash/repeatability. Fit gains/feedforward with safe system ID, not uncontrolled oscillation. Validate production controller on small/large steps, both directions, zero repeat, limits, tracking, chassis cancellation, feedback interruption/e-stop. Compare against baseline and reject inferior/unstable profiles. Report measured capability. Target ≤1° stationary error and ≤0.5° repeatability (goals).

### R11. Vision/mechanism calibration and pre-match health

Setup 6: guided camera roll/pitch/yaw/TX sign, camera-pivot and pivot-robot translations, both HIVE states/alliances, tag-to-opening geometry, partial visibility, multi-tag consistency, latency via synchronized motion, reacquisition. Multiple positions; validate mirrored geometry before using. Setup 7: actual mechanism direction/power/current, transport/stage/release delays with installed motors. Setup 5/hood: measured safe gaps and travel/settle; preserve flywheel tuner. Read-only pre-match diagnostic ~60s or less: hardware, selected ball path, encoder/ref/limits, camera/pipeline, alliance, Pinpoint, all calibration compatibility, battery, available autos and shooting envelopes. No unexpected motion; powered tests deliberate. READY/DEGRADED/UNSAFE and exact fix.

### R12. Pinpoint/Pedro autonomous accuracy

Use existing supported Pedro/Pinpoint tuning and actual dependency APIs. Measure motor/pod directions, offsets, scale, heading conventions, forward/strafe/rotation accuracy, velocity, acceleration/deceleration, translational and heading gains and tolerances. No placeholder certification. Use fixed absolute or consistently accumulated target poses, corrections from actual measured pose, not next relative move from erroneous end. Require position/heading/velocity settling, not just follower idle. Park from actual current location on failure; deadline wall-clock, no clipped-dt timing or overtime settling. Timed fallback only if separately characterized and selected, report reduced accuracy. Coordinate chassis aiming with follower using one drive owner. Use shared scoring in OPEN_LOOP and velocity mode; no timed bypass. Shared Setup 7 names/powers/directions, actual stage sensor/known preload, jam monitoring, no false releases. Verify legal routes/current-season constraints. Repeated tests both alliances and degraded shooter/vision/localization.

## P3 — Joint trajectory optimization and shooter calibration

### R13. One joint optimizer (yaw + hood + RPM + release time)

Consolidate `MovingShot`, `MotionShotSolver`, `ShotTable` into authoritative `JointShotOptimizer` or equivalent integrated with actual Match/auto/ScoringSequencer. Jointly evaluate feasible yaw, hood, RPM and release-time combinations with compression/ball type. Predict actual muzzle pose and velocity at release from robot pose, velocity/acceleration, chassis yaw/rate/acceleration, measured turret angle/rate, pivot and muzzle lever arms, actuator response, feed delay and uncertainty. Ball inherits muzzle velocity (translation and rotations). Use calibrated target opening/height/orientation, ball dimensions and separate pollen/nectar physics-informed models; experimentally fit launch efficiency, compression, drag/spin corrections and flight time as identifiable. Do not claim ideal physics sufficient. Maintain consistent units/frames.

Evaluate opening intersection, usable clearance accounting for ball radius, entry angle, flight time, sensitivity to yaw/hood/RPM/compression/timing uncertainty, mechanism readiness time and recovery. Prefer forgiving feasible regions over narrow center-hit solutions. Prioritize safety/feasibility, predicted scoring reliability/robustness, entry geometry, ready time, throughput then energy. Prefer keeping current RPM when equally robust alternatives exist. Predict actual future RPM/hood/turret rather than instant actuation. Bounded deterministic solver, cached/precomputed candidate families, warm starts and compute budget; no unvalidated extrapolation. Validated stationary fallback or inhibit when uncertain/nonconvergent/out-of-envelope. No arbitrary probability claims.

### R14. Dynamic Shooter AutoTune (Setup 8)

Guided per-ball-type experiments starting with validated settings, distances in safe range, repeated shots. Operator labels made/missed/long/short/left/right/measured displacement/invalid. Fit robust physically informed models, not high-order sparse fits or unnecessary neural nets/RL. Build multidimensional shooting surface (distance, RPM, hood, compression, type, exit speed, flight time, entry angle, dispersion/outcome), not only distance->one pair. Seek middle of broad reliable regions. Use robust nonlinear least squares, bounded active experimental design/Bayesian optimization if justified to select informative safe trials. Do not infer many independent parameters from binary labels alone.

Timing: actual collection/staging/feed-to-release delay and variation, recovery, flight time via synchronized sensor logs and manual slow-motion video where needed; RPM alone cannot measure flight time. Moving experiments: left/right strafe, toward/away, rotation, combinations, increase speed gradually. Diversify distance/direction to identify biases and motion/delay corrections. Held-out stationary and moving validation; per-type speed/distance envelopes and uncertainty. Recommend next test; keep aggressive motion and predictive release disabled until validated. Compare profiles/rollback using R09.

## P4 — Advanced scoring, throughput and operations

### R15. Moving shots and predictive release

Predict release position and inherited muzzle velocity, including chassis/turret rotation and acceleration if reliable. Jointly adjust yaw, hood and RPM for sideways, longitudinal, rotating and combined movement; no fixed universal lead rules. Propagate pose/velocity, target, turret tracking, RPM/hood/compression, release/flight-time variation and empirical dispersion into conservative miss region at actual opening. Only label statistically validated probability as such; otherwise engineering confidence. Block when unreachable, stale HIVE, uncertain staging or invalid envelope. Progress stationary -> slow strafe -> slow longitudinal -> rotation -> combined -> higher speeds only with held-out validation.

Predict time until valid shot window and actual mechanism states at ball exit. Initially conventional readiness. Enable early feed only after validated bounded release predictions and safety; never during uncertain unwind/tip/localization/timing. Maintain coherent committed shot plan with compatible continuous tracking. No predictive feature may reduce basic reliability.

### R16. Adaptive pre-spin, throughput and bottleneck analysis

Pre-spin intelligently from possession, shoot intent, distance, reachability and upcoming opportunities; explicit continuous pre-spin and cancel. Avoid needless full speed, RPM chatter and noisy range changes. Parallelize collection, aim, staging, compression, hood and RPM readiness where safe. Measure per-stage latency, release variation, flight, recovery, inter-shot interval, successful release and observed scores. Live analysis identifies actual limiting mechanism, targeting confidence or driver positioning; recommend measured bottleneck improvements, not speculation.

### R17. Shooting-zone recommendations

Optional telemetry/haptic suggestions of nearby high-reliability positions or directions based on validated shot surface, historical accuracy, pose, HIVE position, turret margin, time to ready and possession. No automatic navigation in default TeleOp; no assumed opponent tracking. Verify legal and safe autonomous movement.

### R18. Logs, learning and replay

Structured timestamped match/shot IDs: pose/velocity/accel, actual turret angle/rate/command/backend/reachability/unwind, HIVE and opening state, vision age/confidence/uncertainty, shot plan yaw/hood/RPM/entry/miss region, actual RPM/estimated hood, compression, ball path/type, feed/release evidence and timing, observed outcome, voltage, faults/interlocks and loop timing. Bounded buffers, minimal synchronous I/O, CSV export and desktop analysis. Report accuracy/dispersion, release/cycle time, reacquisition/unwind, vision outages, jams, recovery, auto error and bottlenecks. Distinguish release from score and uncertain labels. Learn interpretable bounded corrections (yaw/range/RPM/hood/timing/motion/launch efficiency) from sufficient actual data, robust fit/holdout, operator approval/rollback; no blind match updates.

Recorded-sensor deterministic replay against old/new code for targeting, tips, occlusion, unwind, gates, faults, auto and regressions. Optional supervised real hardware-in-loop, distinct from software replay. Never blindly replay motor commands on robot. Simulate turret/chassis/feedback/vision latency/HIVE tips/ball path/flywheel/hood/comp/trajectory with parameter sweeps and fault injection; simulation is not field proof.

### R19. Control Hub performance

Measure loop rate/latency/jitter and solver runtime on actual hub when available. Bounded math and allocations, supported REV bulk caching, timestamped readings, no blocking sleeps, careful telemetry and buffered logs. Fast safety/control, new-frame vision, slower bounded optimization/diagnostics; cached solutions, deterministic fallback on timeout. Handle exceptions; preserve responsive independent driving. Do not assume unlimited computation.

## 4. Test matrix and release gates (R20)

Preserve existing tests; meaningful integration assertions against production paths, not inflated check counts. Test:
- Feedback: all backends, power cycle at angles, wrap both ways, invalid voltage, alias/missing/stale/frozen samples, incorrect zero, accidental reset, disagreement, stall, e-stop/PWM recovery, neutral output bounds, stopping margins and ±120 travel.
- Vision: both alliances/unknown/opponent tags, axes, duplicate frames, missing pose history, single/partial/multiple tags, tips/conflicts, stale opening vs fixed HIVE, translation/rotation during occlusion, localization reset.
- Unwind/drive: blind-sector crossing ±180, opposite-side reachability, predicted unwind, reversal/cancel, transient reachability and limit oscillation, no forbidden path, no auto chassis rotation from R1, explicit assist/override, counter-rotation/translation feedforward.
- Scoring: both ball paths, known/missing/unknown/mixed balls, staging, comp/hood transitions, speed/setpoint changes, false RPM dip, empty release, timeout/jam, e-stop during backoff/feed, committed balls, manual fallback and disconnected hardware.
- Optimizer: multiple feasible settings, robustness and clearance/entry, actuator times/limits, uncertainty, warm starts/RPM continuity, nonconvergence/timeout/no solution, boundaries, all motion axes and combined, unvalidated envelopes, predictive release gated.
- Calibration: corrupt/incompatible files, dependencies, hardware changes, partial setup, comparison, quick/full, verification fail, rollback, competition lock.
- Auto: both routes/alliances, actual pose error, timeout/failed shot, vision/localization/shooter failure, jams, safe park from actual pose, wall-clock deadline.

Build with real FTC SDK/Pedro dependencies; disclose stubs and blockers. Physical acceptance checklist: motor-driven transfer (pollen, nectar, alternating, isolation, one ball, retention during driving, full speed, jam, lower battery); loaded turret clearance/cables/feedback/stopping/step repeats/occlusion/unwind; actual field vision both alliances and HIVE states; stationary/mixed/continuous shots then moving and predictive only after validation; repeated auto both alliances and faults. Record sample sizes/conditions.

Engineering goals, not existing measurements: 240° usable if mechanically safe; ≤1° aim error, ≤0.5° return variation; ≥90% stationary scoring within validated envelope, ≥98% transfer success; autonomous ~1 in/1° or better where feasible; 20/20 fallback runs, ≥19/20 preload-and-park runs; predictable robot-centric controls, zero unauthorized chassis rotation, no uncertain automatic shots, validated moving-shot envelopes, rapid tuning/diagnostics.

## 5. Delivery sequence and progress tracking

- P0 R01–R04: safety, controls, integrated transfer, sequencing, reliable manual/stationary and basic auto. Deliver a buildable baseline first.
- P1 R05–R08: persistent model, correct tag/tip logic, predictive tracking/unwinding, fast turret.
- P2 R09–R12: unified tuning, dependency/config system, turret ID, vision/mechanisms, diagnostics and accurate auto.
- P3 R13–R14: joint optimizer and multidimensional experimental calibration, validated stationary fallback.
- P4 R15–R19: moving shots, predictive release, adaptive pre-spin, throughput, zone advice, analytics/replay/performance.
- R20: tests and physical validation gates throughout.

Each stage: update status/checklist, commit coherent changes, run relevant regression tests and build where possible. Provide changed-file summary, actual results, remaining risks, wiring/hardware/config instructions, controls, calibration workflow and physical checklist. Keep unvalidated features off. If context runs low, update the status file and stop at a coherent checkpoint so another session can resume without redoing work.

Final objective: driver drives naturally robot-centric, collects and holds shoot; robot handles persistent HIVE tracking, safe ±120° turret and unwinding, correct target, coordinated compression/hood/RPM, accurate release and motion compensation. Team can tune quickly, diagnose faults and improve from actual measurements. Prioritize measured reliability, accuracy and throughput over feature count.
