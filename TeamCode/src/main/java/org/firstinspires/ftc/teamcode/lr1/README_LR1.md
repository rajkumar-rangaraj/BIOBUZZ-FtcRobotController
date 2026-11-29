# LR1 robot code (team 37102 Technically Functional)

Code for the new robot **LR1** (event 5 Dec 2026). Design reference: BioBuzzBot2 `docs/SOFTWARE_PLAN.md`,
`docs/WIRING.md`, `docs/TEST_PLAN.md`, `docs/BENCH_TESTS.md`, `cad/params.py`.

| Package | What is in it |
|---|---|
| `lr1.hw` | `LR1Config` (every config name, port, limit - the ONLY place names are spelled), `LR1Hardware` (the only class that calls `hardwareMap`; missing devices are allowed), `CsvLog` |
| `lr1.logic` | pure Java, unit tested: `TurretMath` / `TurretGuard` (soft limits 10..350 deg), `MotorGuard` (motor protection), `ShotTable`, `BlockerSequence`, `G407Counter`, `FlywheelController`, `CheckEvaluators` (PASS/FAIL rules), ... |
| `lr1.subsystems` | `Turret` (limits + guard + manual zero), `Shooter` (software flywheel control + ready gate), `ProtectedMotor` |
| `lr1.test` | `LR1ComponentTest`, `LR1AutoCheck`, `LR1PinpointTest` and the shared `ComponentCheck` / `Checks` |
| `lr1.bench` | bench OpModes from BENCH_TESTS.md (BL0, BL1, I6, S2, S-cal, servo PWM, wiring system check) |
| `lr1.pedro` | `LR1PedroConstants`, AutoTune procedures `LR1PedroTuning`, Pedro localization / line tests - see [PEDRO_SETUP.md](PEDRO_SETUP.md) |
| `lr1.auto` | `LR1 AUTO RED/BLUE (skeleton)` - compiles, shoots preloads, parks; TODOs marked |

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
3. **A** runs it, **B** stops everything at once.
   * Motors (each wheel, indexer, rollers): + power then - power, 1.2 s each, low power (drive 0.30, indexer 0.30,
     rollers 0.40). PASS = encoder counts, encoder sign = power sign, speed >= 50 % of power x free speed, current
     below the limit. MotorProtection cuts the motor above 4 A (or a stall) -> FAIL.
   * Drive all directions: forward, back, left, right, turn CCW, turn CW; every wheel sign must match the mecanum mix.
     Asks "robot on blocks?" once.
   * Turret: first turn it **by hand onto the alignment mark** and press **X** (zero = 180 deg). Then A swings it
     +30 / -30 deg around the mark at <= 0.15 power, always inside the soft limits; fails on a wrong sign, encoder
     fault or > 2 A.
   * Shooter: software controller to 2600 RPM; PASS = ready (1.5 % for 60 ms) within 4 s, current at speed < 3 A.
   * Kicker / blocker / scoop have no sensor: after the run press **Y** if you saw it move right (PASS) or **RB** if
     not (FAIL). The scoop only runs with the chord **LB + RB + A** (it swings 170 deg).
   * Pinpoint (READY and no drift while still), camera (streams, fps), battery, hubs (2 hubs, input voltages).

### LR1 Auto Check - everything in a row

INIT, PLAY, answer: robot on blocks? (no = drive skipped), turret on the mark? (yes = zero + test), scoop? (LB + RB + A
or B). It runs every check, asks "did it move correctly?" for the servos, and ends with a PASS / WARN / FAIL / SKIP
table on the screen and in `autocheck_*.csv`. B aborts the running check. Unplugged devices are SKIP.

### LR1 Pinpoint Test - pushes by hand

X = reset + IMU calibration (robot still). D-pad left/right picks FORWARD 1 m / LEFT 1 m / ROTATE 360; A starts at a
tape mark, push the robot, A finishes. PASS: 1000 +- 30 mm along, < 60 mm sideways; rotate 360 +- 3 deg and < 50 mm
drift. "X/Y went DOWN" = flip that pod direction in `LR1Hardware.PINPOINT_*_DIR` (also used by Pedro).

### Bench OpModes (group "LR1 Bench", BENCH_TESTS.md)

`LR1 System Check (wiring)`, `LR1 S2 Ball Count`, `LR1 I6 Indexer Run-in + Speed Step`, `LR1 S-cal Shooter Speed +
Scatter`, `LR1 BL0 Blocker Back-drive Torque`, `LR1 BL1 Blocker 200 Cycles`, `LR1 Servo PWM-off Test`.

## Unit tests

`.\gradlew.bat :TeamCode:testDebugUnitTest --tests "org.firstinspires.ftc.teamcode.lr1.*"` (pure logic in `lr1.logic`).
