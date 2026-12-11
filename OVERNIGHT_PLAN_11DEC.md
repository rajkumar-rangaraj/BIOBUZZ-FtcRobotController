# Overnight work: bring today's shooting fixes into the competition OpModes (for the 13 Dec event)

Written 10 Dec, late. Robot: LR1 (team 37102). The robot is **off overnight**: no installs, no adb, no robot runs.
Work in `C:\repo\FtcRobotController-shoot-web`. Done = everything below committed on a new branch, all unit tests
passing (`./gradlew.bat -q :TeamCode:testDebugUnitTest assembleDebug`), and a short morning report (what changed,
what to test on the robot, anything left undecided). **Do not push, do not merge into `driver-map`, do not install.**

## What was proven on the robot on 10 Dec (the reference)

The bench OpMode `lr1/bench/ShootRig.java` (+ `LR1BenchShootWeb.java`) is the behaviour the team tested and
accepted ("all worked"):

1. Drop gate LOCK **85 servo deg** (0.283), UNLOCK 0. 65 and 70 let balls through. Already global in `LR1Config`.
2. **Hold-to-shoot**: RB held = gate unlocks at once, indexer feeds at **0.9**, kicker on. No back-off, no wait.
   Release RB = gate locks at once, kicker off at once, indexer back to hold.
3. **Kicker OFF while the gate is locked**. Running it pushed the stack onto the lock (the printed lock part broke
   once today).
4. Kicker direction: `LR1Config.KICKER_REVERSED = true`, applied in `LR1Hardware`. Global, done.
5. Servo PWM after a Driver Hub STOP: `LR1Hardware` calls `LynxServoController.forgetLastKnown()`. Global, done.
6. **"Still" threshold**: a parked indexer encoder reads -20 / 0 / +20 ticks/s, so a `< 20` still test never
   passes. ShootRig uses **< 45**. With 20 the gate hung open for 7 s.
7. Flywheel sag: a 4-ball volley at 2600 RPM dropped to about 1450 RPM; recovery takes about 1 s.

## Tasks, in priority order

### 1. Branch (first)
- `git switch -c event-13dec shoot-web`, then `git merge driver-map`. That brings in 80e5e89, the bench-only
  `LR1BenchTurretSwing`, which is the only commit `driver-map` has that `shoot-web` lacks.
- Run all tests.

### 2. Still threshold, all OpModes (HIGH: the gate can hang open)
- Add a config value of 45 ticks/s, e.g. `TeleOpConfig.idxStillTicksPerS = 45` (and an `LR1Config` constant for
  non-TeleOp code). Use it wherever "still" or "moving" decides the gate or packing:
  - `teleop/DriverMapLogic.java`: `idxMoving` (about line 923), `lastIdxFwdT`, the pack rule (about line 1265).
  - `teleop/ManualLogic.java`: `feedMoving` (about line 333), the pack rule (about line 572).
  - `auto/LR1AutoBase.java`: `indexerStill` (about line 428).
  - `hw/LR1Hardware.java`: `blockWhenFeedStill` (about line 443).
- **Keep 20** where it detects a stall (MotorGuard) or back-off direction.
- Add **CLOSING timeouts** so the gate always locks in the end:
  - `DriverMapLogic` CLOSING: the `t - lastMoveT >= closeStillS` part has no cap today.
  - `ManualFeed` CLOSING: `heldOpen` only warns.
  - `BlockerSequence` CLOSING.
  - Cap each at about 1.0 s after entering CLOSING, and log or telemetry the reason.
- Tests: a case for each where `idxVel` cycles -20 / 0 / +20 and the gate must reach CLOSED / IDLE / BLOCKED.
  Existing tests to extend: `DriverMapLogicTest`, `ManualFeedTest`, `ManualLogicTest`, `BlockerSequenceTest`,
  `StillWaitTest`.

### 3. MANUAL TeleOp: kicker off while locked (HIGH)
- `teleop/ManualLogic.java` about line 391: the kicker now runs by itself whenever the flywheel is at speed
  (`kickOk`), including while the gate is LOCKED. Change it to run **only while the feed is shooting**, with the
  gate open (ManualFeed in FEED / blocker retracted).
- `ManualLogicTest` about lines 168-187 asserts the old behaviour ("by itself, no button"). Update it.

### 4. MANUAL TeleOp: hold-to-shoot + feed 0.9 (as ShootRig)
- RB held with the flywheel on = gate OPEN + feed **0.9** + kicker, at once (no BACKOFF 0.15 s, no OPEN dwell
  0.40 s). Release = lock at once, kicker off.
- `ManualFeed.feedPower` 0.8 → 0.9.
- Keep LB pause, the B stop and the fault paths working. Keep the existing "pause the feed below 85 % RPM" rule
  unless it fights hold-to-shoot; report what you chose.
- Update the README button map and the MANUAL telemetry help lines.

### 5. RED / BLUE TeleOp (DriverMapLogic): DO NOT redesign
- Do task 2 only (threshold + CLOSING cap). Hold-to-shoot in the driver-map state machine is a big change (a
  2,099-line, heavily tested file) two days before the event. **Write a short proposal instead**: what it would
  take, the risks, the tests. Also cover feed 0.19 → 0.9 (it now pauses about 1 s per ball until the RPM is back,
  which is slow but accurate). The team decides in the morning.

### 6. AUTO
- The shooting AUTO is `@Disabled` for the event. Event AUTOs (PARK, LEAVE BALLS + PARK) don't shoot.
- Only task 2 applies (`LR1AutoBase`, `BlockerSequence`). Don't enable or redesign the shooting AUTO.

### 7. Loop time (investigate, change only if clearly safe)
- In the 10 Dec web runs the loop went from about 11 ms to about 51 ms, cause unknown.
- In RED / BLUE: every roller current read triggers an **extra full bulk read** (`rollers.freshen = hw::refresh`,
  `LR1TeleOpBase` about line 162, `ProtectedMotor` about line 70). The indexer, turret and shooter also read current
  often.
- Measure with the unit-test sims where possible. Report the cost of each, and propose reading currents every 5th
  loop as ShootRig does. Make the change only if tests prove it doesn't weaken jam detection.

### 8. Cleanup
- `LR1Config` about line 284: the javadoc says LOCK 70, but the value is 85.
- `LR1BenchBL0` about line 18: the comment says 65.
- README: the LOCK value; the kicker reverse; the "kicker only while shooting" rule.

## Rules
- Pure-Java logic + unit tests first; hardware code stays thin.
- Every behaviour change gets a test.
- Don't touch `BLOCKER_V17` (stays false), the flywheel PID or the shot table.
- Commit in small steps with clear messages.
- If something is unclear, write it in the report instead of guessing.

## Morning report must include
1. The branch name and its commits.
2. Test results.
3. A robot test checklist for each OpMode (MANUAL, RED, BLUE, PARK autos), covering:
   - the gate locks after shooting (no hang);
   - the kicker stays still while locked;
   - hold-to-shoot in MANUAL;
   - two runs with a Driver Hub STOP in between (the servo PWM fix).
4. The RED / BLUE hold-to-shoot proposal.
5. The loop-time findings.
