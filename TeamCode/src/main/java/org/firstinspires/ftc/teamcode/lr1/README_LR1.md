# LR1 robot code (team 37102 Technically Functional)

Code for the new robot **LR1** (event 5 Dec 2026). Design reference: BioBuzzBot2 `docs/SOFTWARE_PLAN.md`,
`docs/WIRING.md`, `docs/TEST_PLAN.md`, `docs/BENCH_TESTS.md`, `cad/params.py`.

| Package | What is in it |
|---|---|
| `lr1.hw` | `LR1Config` (every config name, port, limit - the ONLY place names are spelled), `LR1Hardware` (the only class that calls `hardwareMap`; missing devices are allowed), `CsvLog` |
| `lr1.logic` | pure Java, unit tested: `TurretMath` / `TurretGuard` (soft limits 10..350 deg, speed cap, encoder watchdog), `MotorGuard` (motor protection), `ShooterGuard`, `ShootInterlock`, `ShotTable`, `BlockerSequence`, `G407Counter`, `FlywheelController`, `CheckEvaluators` (PASS/FAIL rules), ... |
| `lr1.subsystems` | `Turret` (limits + guard + manual zero), `Shooter` (software flywheel control + ready gate + guard, 4000 RPM cap), `ProtectedMotor` |
| `lr1.test` | `LR1ComponentTest`, `LR1AutoCheck`, `LR1PinpointTest` and the shared `ComponentCheck` / `Checks` |
| `lr1.bench` | bench OpModes from BENCH_TESTS.md (BL0, BL1, I6, S2, S-cal, servo PWM, wiring system check) |
| `lr1.pedro` | `LR1PedroConstants`, AutoTune procedures `LR1PedroTuning`, Pedro localization / line tests - see [PEDRO_SETUP.md](PEDRO_SETUP.md) |
| `lr1.auto` | `LR1 AUTO RED/BLUE (skeleton)` - compiles, shoots preloads only when the interlocks pass, parks; TODOs marked |

## Driver Station configuration ("LR1")

Configure exactly these names (Driver Station -> Configure Robot). Expansion Hub RS485 address **2**.

| Name | Hub / port | Device type | Notes |
|---|---|---|---|
| `fl` | Control Hub motor 0 | goBILDA 5202/3/4 series motor | 435 RPM, reversed in code |
| `bl` | Control Hub motor 1 | goBILDA 5202/3/4 series motor | 435 RPM, reversed in code |
| `turret` | Control Hub motor 2 | goBILDA 5202/3/4 series motor | 435 RPM, 2.75:1 turret kit, soft limits 10..350 deg |
| `shooter` | Control Hub motor 3 | goBILDA 5202/3/4 series motor | 6000 RPM, belt 1:1 |
| `fr` | Expansion Hub motor 0 | goBILDA 5202/3/4 series motor | 435 RPM |
| `br` | Expansion Hub motor 1 | goBILDA 5202/3/4 series motor | 435 RPM |
| `indexer` | Expansion Hub motor 2 | goBILDA 5202/3/4 series motor | 1150 RPM, BRAKE |
| `rollers` | Expansion Hub motor 3 | goBILDA 5202/3/4 series motor | 1150 RPM |
| `kicker` | Control Hub servo 0 | **Continuous Rotation Servo** | 25-4 at 5 V; servo port 1 stays EMPTY |
| `scoop` | Control Hub servo 2 | Servo | 25-2; servo port 3 stays EMPTY |
| `blocker` | Expansion Hub servo 0 | Servo | 25-2 + springs; servo port 1 stays EMPTY |
| `pinpoint` | Control Hub I2C bus 0 | goBILDA Pinpoint Odometry Computer | 2 x 4-bar pods |
| `Webcam 1` | Control Hub USB 2.0 | Webcam | C270 on the turret |

The encoders are on the same port numbers as their motors. No ball sensors (counting is sensorless, G407).
Every test runs with only part of this configured: missing names are listed and skipped.

## Tests (group "LR1 Test")

Logs: `/sdcard/FIRST/lr1/*.csv` -> `adb pull /sdcard/FIRST/lr1`.

### LR1 Component Test - one component at a time

1. Battery >= 12.5 V. Robot **on blocks** if you test the drive. No balls in the robot.
2. INIT, PLAY. D-pad up/down chooses a component; the screen shows its config name, planned port, where the config
   really put it, what + should mean, live encoder / velocity / current, and the result.
3. **A** runs it. **B** stops it at once: the running check's motors 0, kicker 0, blocker to BLOCK, scoop PWM OFF
   (the scoop goes limp where it is - it does not return to STOW), then every motor 0 and the blocker to BLOCK
   (`LR1Hardware.stopAll`). The same safe stop runs when the OpMode ends or crashes.
   * Motors (each wheel, indexer, rollers): + power then - power, 1.2 s each, low power (drive 0.30, indexer 0.30,
     rollers 0.40). PASS = encoder counts, encoder sign = power sign, speed >= 50 % of power x free speed, current
     below the limit. MotorProtection cuts the motor above 4 A (or a stall) -> FAIL.
   * Drive all directions: forward, back, left, right, turn CCW, turn CW; every wheel sign must match the mecanum mix.
     Asks "robot on blocks?" once.
   * Turret: first turn it **by hand onto the alignment mark** and press **X** (zero = 180 deg). Then A swings it
     mark -> +30 -> -30 -> mark at <= 0.15 power (>= 0.06 near the target), always inside the soft limits. Each leg
     FAILS at once if the turret has not moved 5 deg toward the target after 0.5 s, travels more than the leg + 10 deg,
     or is not settled within 4 deg after 3 s; also on a wrong encoder sign, > 2 A, or a guard fault (encoder
     watchdog: |power| >= 0.05 with < 2 ticks of motion for 0.25 s, + 0.15 s after the power comes on).
   * Shooter: software controller to 2600 RPM; PASS = ready (1.5 % for 60 ms) within 4 s, current at speed < 3 A.
     The shooter guard FAILS it if power > 0.5 for 0.5 s gives < 10 % of the target (belt / encoder).
   * Kicker / blocker / scoop have no sensor: after the run press **Y** if you saw it move right (PASS) or **RB** if
     not (FAIL). The scoop only runs while the chord **LB + RB + A** is HELD for the whole swing (it swings
     170 deg); letting go stops it (PWM off). Its PWM also goes off once it has settled on the deploy stop, and at the
     end. The blocker ends at BLOCK.
   * Pinpoint (READY and no drift while still), camera (streams, fps), battery, hubs (2 hubs, input voltages).

### LR1 Auto Check - everything in a row

INIT, PLAY, answer: robot on blocks? (no = drive skipped), turret on the mark? (yes = zero + test). Right before the
scoop it asks for the chord: HOLD LB + RB + A for the whole swing (B = skip). It runs every check, asks "did it move
correctly?" for the servos, and ends with a PASS / WARN / FAIL / SKIP table on the screen and in `autocheck_*.csv`.
B aborts the running check (same safe stop as above). Unplugged devices are SKIP.

### Turret zero (every OpMode)

INIT resets every encoder, the turret's too (`LR1Hardware`): the turret angle never carries over from one OpMode to
the next (AUTO -> TeleOp included). Every OpMode that moves the turret needs it turned by hand onto the alignment
mark and **X** in INIT; until then it does not move (System Check: only +-45 deg around where it was at INIT).

### LR1 Pinpoint Test - pushes by hand

X = reset + IMU calibration (robot still). D-pad left/right picks FORWARD 1 m / LEFT 1 m / ROTATE 360; A starts at a
tape mark, push the robot, A finishes. PASS: 1000 +- 30 mm along, < 60 mm sideways; rotate 360 +- 3 deg, < 50 mm end
drift AND never > 120 mm from the start during the turn (WARN > 75 mm; wrong offsets cancel over a full turn - turn
it about its
centre). "X/Y went DOWN" = flip that pod direction in `LR1Hardware.PINPOINT_*_DIR` (also used by Pedro).

### Bench OpModes (group "LR1 Bench", BENCH_TESTS.md)

`LR1 System Check (wiring)`, `LR1 S2 Ball Count`, `LR1 I6 Indexer Run-in + Speed Step`, `LR1 S-cal Shooter Speed +
Scatter`, `LR1 BL0 Blocker Back-drive Torque`, `LR1 BL1 Blocker 200 Cycles`, `LR1 Servo PWM-off Test`.

* System Check: the turret only moves through the `Turret` subsystem (guard on, <= 0.15 power): zeroed (X on the
  mark) = soft limits; not zeroed = at most +-45 deg of encoder travel from where it was at INIT - start it near the
  rear mark. The scoop only moves with LB + RB held too.
* S-cal: target capped at 4000 RPM (`LR1Config.SHOOTER_MAX_RPM`); the `allowHigh` switch allows up to 5800 RPM for at
  most 20 s. The flywheel switches itself off after 120 s ON, and the shooter guard stops it if it gets power but
  does not turn.
* Servo PWM-off test: the scoop takes part only with LB + RB + A held before each scoop move; its PWM is off at the end.

## LR1 AUTO (skeleton)

INIT: turn the turret onto the alignment mark, press X. AUTO only shoots when every interlock passes (screen
"Shooting: OK"): blocker, kicker, indexer, shooter and turret configured, turret zeroed, no turret / shooter / indexer
fault. Otherwise it skips to PARK and shows why. A fault during the volley (turret guard, shooter guard, indexer
JAM / stall - the stall rule watches powers >= 0.15, so the 0.19 / 0.20 indexer powers are covered) stops the feed,
keeps the blocker RETRACTED until kicker and indexer are still for 0.30 s, then BLOCKs, and parks. Turret current is
read every loop (harness limit in the slow zone), indexer current while it is commanded, battery every 10 loops.
While Pedro is not tuned (`FORESIGHT_TUNED = false`) AUTO never drives: it shoots from the start pose if the
interlocks pass - acceptable for testing only - then "parks" in place once the blocker is closed.

Blocker sequence (`BlockerSequence`): a back-off that does not reach -40 ticks in 0.30 s = FAULT with the blocker
never opened; a normal shot dip does not pause the kicker (only a speed out of tolerance for > 0.25 s after the 0.20 s
dip recovery does); no dip for 1.0 s after a shot ends the volley; every close waits for 0.30 s of stillness.

## Unit tests

`.\gradlew.bat :TeamCode:testDebugUnitTest --tests "org.firstinspires.ftc.teamcode.lr1.*"` (pure logic in `lr1.logic`).

## Still to verify on the robot

* The turret really turns at |power| 0.05 - 0.06 (the encoder watchdog trips below that if it sticks; raise
  `TURRET_ENC_FAULT_POWER` slightly if needed). TEST_PLAN T4: overshoot at the soft limits with the new speed cap.
* Indexer stall rule at 0.15: no false JAM during back-off / feeding (MotorGuard, 20 ticks/s for 0.3 s).
* Shooter guard: no false trip on a cold spin-up (0.5 s start-up allowance + 0.5 s).
* Scoop limp after the PWM-off (does it stay stowed?).
