package org.firstinspires.ftc.teamcode.lr1.hw;

/**
 * LR1 robot-configuration names and the numbers that come from the design repo (BioBuzzBot2 docs/SOFTWARE_PLAN.md
 * "Hardware map", docs/ELECTRICAL.md "Ports"). These names are the ONLY spelling used anywhere: configure the Driver
 * Station with exactly these names (bench configs may use other ports, never other names).
 */
public final class LR1Config {
    private LR1Config() {
    }

    // ---- motors (goBILDA 5203) ----
    public static final String FL = "fl";            // CH m0, 435 RPM (3 Dec robot test: fl FWD, fr REV, bl REV, br FWD - LR1Hardware)
    public static final String BL = "bl";            // CH m1, 435 RPM
    public static final String TURRET = "turret";    // EH m2 (30 Nov: swapped with the indexer, shorter cables), 435 RPM on the turret kit
    public static final String SHOOTER = "shooter";  // CH m3, 6000 RPM, belt 1:1 to the flywheel
    public static final String FR = "fr";            // EH m0, 435 RPM
    public static final String BR = "br";            // EH m1, 435 RPM
    public static final String INDEXER = "indexer";  // CH m2 (30 Nov: swapped with the turret), 1150 RPM, BRAKE
    public static final String ROLLERS = "rollers";  // EH m3, 1150 RPM

    // ---- servos (plan: one per 2 A port pair. 6 Dec AS WIRED: kicker CH s4 + blocker CH s5 SHARE the 4-5 pair (one
    //      2 A fuse) - bench-check that the blocker holds BLOCK while the kicker runs; if not, move the blocker to CH s2
    //      and update plannedPort + LR1_full.xml) ----
    public static final String KICKER = "kicker";    // CH s4 (6 Dec, as wired), goBILDA Super Speed in CONTINUOUS mode -> "Continuous Rotation Servo"
    public static final String SCOOP = "scoop";      // EH s3 (6 Dec, as wired), 25-2 position mode -> "Servo"
    public static final String BLOCKER = "blocker";  // CH s5 (6 Dec, as wired), 25-2 position mode -> "Servo"

    // ---- I2C ----
    public static final String PINPOINT = "pinpoint"; // CH I2C 0, goBILDA Pinpoint

    // ---- USB ----
    public static final String WEBCAM = "Webcam 1";   // C270 on the turret, Control Hub USB 2.0 port (team convention)

    // ---- hubs (default names the Driver Station gives them; RS485 address 2 for the Expansion Hub) ----
    public static final String CONTROL_HUB = "Control Hub";
    public static final String EXPANSION_HUB = "Expansion Hub 2";
    public static final int HUB_COUNT = 2;

    public static final String[] MOTORS = {FL, BL, TURRET, SHOOTER, FR, BR, INDEXER, ROLLERS};
    public static final String[] SERVOS = {KICKER, SCOOP, BLOCKER};
    public static final String[] DRIVE = {FL, FR, BL, BR};

    /** device type to pick in the Driver Station "Configure Robot" screen */
    public static String configType(String name) {
        switch (name) {
            case KICKER: return "Continuous Rotation Servo";
            case SCOOP: case BLOCKER: return "Servo";
            case PINPOINT: return "goBILDA Pinpoint Odometry Computer";
            case WEBCAM: return "Webcam";
            default: return "goBILDA 5202/3/4 series motor";
        }
    }

    /** planned port per name, shown by the system check: "CH m0" = Control Hub motor 0, "EH s0" = Expansion Hub servo 0 */
    public static String plannedPort(String name) {
        switch (name) {
            case FL: return "CH m0";
            case BL: return "CH m1";
            case TURRET: return "EH m2";
            case SHOOTER: return "CH m3";
            case FR: return "EH m0";
            case BR: return "EH m1";
            case INDEXER: return "CH m2";
            case ROLLERS: return "EH m3";
            case KICKER: return "CH s4";
            case SCOOP: return "EH s3";
            case BLOCKER: return "CH s5";
            case PINPOINT: return "CH I2C 0";
            case WEBCAM: return "CH USB 2.0";
            default: return "?";
        }
    }

    /** what + power / + encoder should mean (SOFTWARE_PLAN; "CHECK" = sign not known until the robot is built) */
    public static String expectedPlus(String name) {
        switch (name) {
            case FL: case BL: case FR: case BR: return "wheel rolls the robot FORWARD, encoder counts UP";
            case TURRET: return "turret turns CCW seen from above (CHECK), encoder UP";
            case SHOOTER: return "flywheel throws the ball OUT, encoder UP";
            case INDEXER: return "ball moves UP the ramp, encoder UP";
            case ROLLERS: return "ball comes IN (CHECK the sign), encoder UP";
            case KICKER: return "+1 = ball UP into the flywheel (CHECK the sign)";
            case SCOOP: return "position UP = toward STOWED (CHECK)";
            case BLOCKER: return "position UP = toward RETRACT (CHECK)";
            default: return "";
        }
    }

    // ---- motor numbers (goBILDA 5203 output-shaft encoder counts per rev) ----
    public static final double TICKS_435 = 384.5;
    public static final double TICKS_1150 = 145.1;
    public static final double TICKS_6000 = 28.0;

    public static double ticksPerRev(String name) {
        switch (name) {
            case SHOOTER: return TICKS_6000;
            case INDEXER: case ROLLERS: return TICKS_1150;
            default: return TICKS_435;
        }
    }

    /** goBILDA 5203 no-load output speed (RPM at 12 V) */
    public static double freeRpm(String name) {
        switch (name) {
            case SHOOTER: return 6000;
            case INDEXER: case ROLLERS: return 1150;
            default: return 435;
        }
    }

    /** no-load encoder speed at power 1.0 and 12 V (ticks/s): all three gearboxes give ~2800 t/s */
    public static double freeTicksPerS(String name) {
        return ticksPerRev(name) * freeRpm(name) / 60.0;
    }

    // ---- component-test limits (LR1ComponentTest / LR1AutoCheck): power-limited, timed, current cut-off ----
    public static final double TEST_DRIVE_POWER = 0.30;      // wheels in the air (robot on blocks)
    public static final double TEST_INDEXER_POWER = 0.30;
    public static final double TEST_ROLLERS_POWER = 0.40;    // = LOADING power
    public static final double TEST_RUN_S = 1.2;             // per direction
    public static final double TEST_SPIN_UP_S = 0.4;         // ignored for the speed check
    /** free-running speed must reach this fraction of power x free speed (belts / gears / friction take the rest) */
    public static final double TEST_MIN_SPEED_FRAC = 0.50;
    /** free-running current above this (A) = something binds: FAIL (and MotorProtection cuts at TEST_CUTOFF_A) */
    public static double testMaxAmps(String name) {
        switch (name) {
            case SHOOTER: return 3.0;
            case TURRET: return TURRET_LIMIT_AMPS;
            case INDEXER: case ROLLERS: return 2.5;
            default: return 2.0;
        }
    }
    public static final double TEST_CUTOFF_A = 4.0;          // SOFTWARE_PLAN motor protection cutoff
    public static final double BATTERY_OK_V = 12.5;
    public static final double BATTERY_MIN_V = 12.0;

    // ---- indexer drive (v12.1): motor 16T -> 24T HTD to shaft 1; GT2 30T (shafts 1, 3, Gecko 32) / 40T (shafts 0, 2, 4) ----
    public static final double INDEX_MOTOR_TO_SHAFT1 = 16.0 / 24.0;   // 1150 -> 767 RPM
    public static final double INDEX_SHAFT1_TO_SHAFT0 = 30.0 / 40.0;  // 767 -> 575 RPM
    public static final double INDEX_LOAD_POWER = 0.19;               // SOFTWARE_PLAN "Speeds": ~0.18 m/s ball speed

    // ---- turret (v12.1 / v13): never above this ----
    public static final double TURRET_POWER_CAP = 0.35;
    /** goBILDA gear-driven turret kit 64T -> 176T = 2.75:1 on a 435 RPM motor: 384.5 x 2.75 / 360 = 2.937 ticks/deg */
    public static final double TURRET_RATIO = 176.0 / 64.0;
    public static final double TURRET_TICKS_PER_DEG = TICKS_435 * TURRET_RATIO / 360.0;
    /**
     * Turret angles are SIGNED degrees, 0 = shooter straight over the INTAKE (robot front), + = CCW from above
     * (CHECK), 180 / -180 = straight back. 13 Dec (coach): HOME = FRONT - the wiring now runs that way, so the alignment
     * mark is at 0 and the allowed range is TURRET_CENTER_DEG +- TURRET_HALF_RANGE_DEG. Nothing mechanical stops the
     * turret: these are software limits only.
     */
    public static final double TURRET_CENTER_DEG = 0.0;
    /** THE one constant for the range: 90 = +-90 around the front for now; 180 later (then every direction is legal) */
    public static final double TURRET_HALF_RANGE_DEG = 90.0;
    public static final double TURRET_MIN_DEG = TURRET_CENTER_DEG - TURRET_HALF_RANGE_DEG;
    public static final double TURRET_MAX_DEG = TURRET_CENTER_DEG + TURRET_HALF_RANGE_DEG;
    /** the alignment mark (ring gear line meets housing line) = shooter straight over the intake; INIT zeroes there */
    public static final double TURRET_MARK_DEG = 0.0;
    public static final double TURRET_SLOW_ZONE_DEG = 25.0;
    public static final double TURRET_SLOW_POWER = 0.15;
    public static final double TURRET_SPEED_CAP_DEG_S = 300.0;
    public static final double TURRET_SLOW_SPEED_DEG_S = 90.0;
    public static final double TURRET_LIMIT_AMPS = 2.0;       // in the slow zone, for TURRET_LIMIT_AMPS_S -> stop
    public static final double TURRET_LIMIT_AMPS_S = 0.1;
    /**
     * Smallest power the turret is ever driven with outside the deadband (seek / component test): above static
     * friction, so a healthy turret always moves. MEASURE on the robot (TEST_PLAN T4): the lowest power that starts
     * the turret from rest, + margin; must stay below TURRET_SLOW_POWER.
     */
    public static final double TURRET_MIN_POWER = 0.10;
    /** seek deadband: |error| below this -> power 0 (no creeping at powers that cannot beat friction) */
    public static final double TURRET_DEADBAND_DEG = 1.5;
    /**
     * Encoder watchdog: |power| >= this and the encoder moved < TURRET_ENC_FAULT_TICKS for TURRET_ENC_FAULT_S
     * (+ TURRET_ENC_STARTUP_S right after the power came on) -> stop. = TURRET_MIN_POWER: every power the code uses
     * on purpose (incl. the 0.15 slow zone and the component test) is watched, while powers below it (speed-cap
     * reduction, nothing commanded) cannot give a false fault on friction. SOFTWARE_PLAN said 0.15.
     */
    public static final double TURRET_ENC_FAULT_POWER = TURRET_MIN_POWER;
    public static final double TURRET_ENC_FAULT_S = 0.25;
    public static final double TURRET_ENC_STARTUP_S = 0.15;
    public static final int TURRET_ENC_FAULT_TICKS = 2;
    /** outward speed cap ramps from TURRET_SLOW_SPEED_DEG_S at the slow-zone edge to the full cap this far outside it */
    public static final double TURRET_APPROACH_DEG = 20.0;
    /**
     * Turret LOAD RANGE: the indexer may move a ball into the turret only with the turret within
     * TURRET_LOAD_HALF_DEG of TURRET_LOAD_CENTER_DEG (chassis frame, same signed angles). PHYSICAL, not a code rule
     * (BioBuzzBot2 DESIGN.md "LOAD RANGE 90..270", SOFTWARE_PLAN "Turret LOAD RANGE", REVIEWS 6b): near turret 0 the
     * kicker (on the turret) sits on the backing side and pushes the ball against the last indexer Gecko 32 (both
     * over-squeeze); the hand-off cradle was only proven over 90..270. 13 Dec: with HOME = FRONT +-90 the turret can
     * only touch this range at its +-90 limits - an OPEN QUESTION for the coach (MORNING_REPORT_11DEC "13 Dec"). Do
     * NOT move it to 0 before the TEST_PLAN I8 hand-off bench test passes at turret 0 / +-45 / +-90.
     */
    public static final double TURRET_LOAD_CENTER_DEG = 180.0;
    public static final double TURRET_LOAD_HALF_DEG = 90.0;
    /** component test: low-power swing either side of the mark */
    public static final double TEST_TURRET_POWER = 0.15;
    public static final double TEST_TURRET_SWING_DEG = 30.0;
    /** component test leg: must have moved this far after TEST_TURRET_PROGRESS_S, never more than the leg + overtravel */
    public static final double TEST_TURRET_MIN_PROGRESS_DEG = 5.0;
    public static final double TEST_TURRET_PROGRESS_S = 0.5;
    public static final double TEST_TURRET_OVERTRAVEL_DEG = 10.0;

    // ---- servo PWM range for goBILDA 2000-series servos: 500 .. 2500 us = the full 300 deg in position mode ----
    public static final double GOBILDA_PWM_MIN_US = 500;
    public static final double GOBILDA_PWM_MAX_US = 2500;
    public static final double SERVO_RANGE_DEG = 300.0;

    // ---- blocker (v12.1 drop gate, 10 Dec): servo 85 deg = BLOCK (LOCK), servo 0 deg = RETRACT (UNLOCK); a 85 deg
    //      swing toward position 0 (the old crank swung 135 deg the other way, 0.30 -> 0.75) ----
    // ---- v17 blocker (8 Dec; BioBuzzBot2 docs/SOFTWARE_PLAN.md 1-7, BLOCKER_V17_PROPOSAL.md): REX stop, no springs.
    //      NOT ON THE ROBOT YET - switch BLOCKER_V17 to true only once the v17 blocker is fitted and calibrated
    //      ("LR1 Blocker v17 Cal"). false = exactly the v12.1 behaviour below. ----
    public static final boolean BLOCKER_V17 = false;

    /** v17 hood spacer fitted -> its RETRACT crank angle (deg), one per spacer (SOFTWARE_PLAN item 7) */
    public enum BlockerSpacer {
        S0("LR07S0", 150.0), S15("LR07S15", 156.0), S3("LR07S3", 162.0);

        public final String part;
        public final double retractDeg;

        BlockerSpacer(String part, double retractDeg) {
            this.part = part;
            this.retractDeg = retractDeg;
        }
    }

    /**
     * v17 optional RETRACTED switch (review G8, manager decision): a CHANGEOVER (SPDT) microswitch, common to ground, on
     * TWO Expansion Hub digital channels with pull-ups - the NO contact on "blockerSwitchNO", the NC contact on
     * "blockerSwitchNC". Used only if BOTH are configured (and only with BLOCKER_V17).
     */
    public static final String BLOCKER_SWITCH_NO = "blockerSwitchNO", BLOCKER_SWITCH_NC = "blockerSwitchNC";

    /**
     * The two SPDT readings (getState(): true = HIGH) -> pressed (true) / released (false) / INVALID (null): pressed =
     * NO LOW and NC HIGH; released = NO HIGH and NC LOW; both HIGH (unplugged) or both LOW (a zero-filled failed read)
     * = invalid.
     */
    public static Boolean decodeBlockerSwitch(boolean noHigh, boolean ncHigh) {
        if (!noHigh && ncHigh) {
            return Boolean.TRUE;
        }
        if (noHigh && !ncHigh) {
            return Boolean.FALSE;
        }
        return null;
    }

    /** which hood spacer is fitted (set on the robot; shown in INIT) */
    public static final BlockerSpacer BLOCKER_V17_SPACER = BlockerSpacer.S0;
    public static final double BLOCKER_V17_BLOCK_DEG = 19.0;
    /**
     * CALIBRATION PLACEHOLDER (v17): servo position = POS_AT_0_DEG + crank deg * POS_PER_DEG. Measure with "LR1
     * Blocker v17 Cal" (crank at 19 deg and at the spacer's RETRACT) and set both numbers before BLOCKER_V17 = true.
     */
    public static final double BLOCKER_V17_POS_AT_0_DEG = 0.0;                    // CALIBRATE
    public static final double BLOCKER_V17_POS_PER_DEG = 1.0 / SERVO_RANGE_DEG;    // CALIBRATE

    /** v17 crank angle (deg) -> servo position (placeholder calibration above) */
    public static double blockerV17Pos(double crankDeg) {
        return BLOCKER_V17_POS_AT_0_DEG + crankDeg * BLOCKER_V17_POS_PER_DEG;
    }

    public static final double BLOCKER_V17_BLOCK_POS = blockerV17Pos(BLOCKER_V17_BLOCK_DEG);
    public static final double BLOCKER_V17_RETRACT_POS = blockerV17Pos(BLOCKER_V17_SPACER.retractDeg);

    /** v17: every blocker command stays between BLOCK and the selected spacer's RETRACT, never beyond */
    public static double clampBlockerV17(double pos) {
        double lo = Math.min(BLOCKER_V17_BLOCK_POS, BLOCKER_V17_RETRACT_POS);
        double hi = Math.max(BLOCKER_V17_BLOCK_POS, BLOCKER_V17_RETRACT_POS);
        return Double.isFinite(pos) ? Math.max(lo, Math.min(hi, pos)) : BLOCKER_V17_BLOCK_POS;
    }

    /** the blocker servo position to write (v17: clamped to BLOCK..RETRACT of the fitted spacer, never beyond) */
    public static double blockerPos(boolean retract) {
        double p = retract ? BLOCKER_RETRACT_POS : BLOCKER_BLOCK_POS;
        return BLOCKER_V17 ? clampBlockerV17(p) : p;
    }

    /** INIT line: which blocker the code drives */
    /** the v17 servo calibration is still the placeholder (BLOCKER_V17_POS_AT_0_DEG / _PER_DEG not measured) */
    public static boolean blockerV17Placeholder() {
        return BLOCKER_V17_POS_AT_0_DEG == 0.0 && BLOCKER_V17_POS_PER_DEG == 1.0 / SERVO_RANGE_DEG;
    }

    public static String blockerLine() {
        return BLOCKER_V17 ? String.format(java.util.Locale.US, "v17 (REX), spacer %s %s = RETRACT %.0f deg (pos %.3f),"
                        + " BLOCK %.0f deg (pos %.3f)%s", BLOCKER_V17_SPACER, BLOCKER_V17_SPACER.part,
                BLOCKER_V17_SPACER.retractDeg, BLOCKER_V17_RETRACT_POS, BLOCKER_V17_BLOCK_DEG, BLOCKER_V17_BLOCK_POS,
                blockerV17Placeholder() ? " - CALIBRATION PLACEHOLDER!" : "")
                : String.format(java.util.Locale.US, "v12.1 drop gate: LOCK %.0f deg (pos %.3f), UNLOCK %.0f deg (pos %.3f)",
                BLOCKER_BLOCK_POS * SERVO_RANGE_DEG, BLOCKER_BLOCK_POS, BLOCKER_RETRACT_POS * SERVO_RANGE_DEG,
                BLOCKER_RETRACT_POS);
    }

    /** v12.1 drop gate LOCK = servo 85 deg (coach measured 60 = half way in, chose 65; 10 Dec: 65 and 70 let balls through with a full stack, team chose 85) */
    public static final double BLOCKER_V12_LOCK_DEG = 85.0;
    /** v12.1 drop gate UNLOCK = servo 0 deg (axle fully out) */
    public static final double BLOCKER_V12_UNLOCK_DEG = 0.0;

    /**
     * 10 Dec (coach, measured with "LR1 Gate Angle Test (web)"): servo 0 deg = axle fully OUT (unlocked), 60 = half
     * way in, 157.5 / 225 = fully in. So BLOCK (LOCK) = 85/300 = 0.283 and RETRACT (UNLOCK) = 0.0 in EVERY OpMode -
     * note BLOCK > RETRACT now (the old 0.30 / 0.75 had BLOCK < RETRACT). v17 fitted: the v17 positions everywhere.
     */
    public static final double BLOCKER_BLOCK_POS = BLOCKER_V17 ? BLOCKER_V17_BLOCK_POS
            : BLOCKER_V12_LOCK_DEG / SERVO_RANGE_DEG;
    public static final double BLOCKER_RETRACT_POS = BLOCKER_V17 ? BLOCKER_V17_RETRACT_POS
            : BLOCKER_V12_UNLOCK_DEG / SERVO_RANGE_DEG;
    public static final double BLOCKER_DWELL_S = 0.71;        // kick only >= 0.71 s after RETRACT
    /**
     * 11 Dec: the indexer counts as STILL below this |velocity| (ticks/s) wherever stillness decides the gate or the
     * packing. 10 Dec log: a parked indexer reads -20 / 0 / +20 (one encoder count), so a "< 20" still test never
     * passed and the gate hung open for 7 s; ShootRig uses 45. Stall detection (MotorGuard) and the back-off direction
     * keep 20.
     */
    public static final double INDEXER_STILL_TPS = 45.0;
    /** 11 Dec: a gate CLOSING never lasts longer than this (s): past it the gate LOCKs whatever the still check says */
    public static final double GATE_CLOSING_CAP_S = 1.0;
    // TODO(robot tuning, review 4 #8): dwell 0.71 -> ~0.30 s (1 Dec sim) - change only after BL1 shows the crank is out by then
    public static final double BLOCKER_CRANK_R_M = 0.0273;    // crank pin radius = BL0 string radius
    public static final double BLOCKER_BACKDRIVE_MAX_NM = 0.06;

    // ---- shooter (sim/shot_dynamics, SHOT_SIM.md) ----
    public static final double[] SHOOTER_RPM_PRESETS = {2442, 2600, 2700, 2838, 3000, 3200, 3400};
    /**
     * Shot table: distance to the CELL (in) -> flywheel RPM. The numbers live in ONE place,
     * lr1.logic.ShotTableData (may be regenerated by the simulation). TUNE with TEST_PLAN S0 / S2 on the real robot;
     * ShotTable interpolates and clamps at the ends.
     */
    public static final double[] SHOT_DIST_IN = org.firstinspires.ftc.teamcode.lr1.logic.ShotTableData.DISTANCE_IN;
    public static final double[] SHOT_RPM = org.firstinspires.ftc.teamcode.lr1.logic.ShotTableData.RPM;
    /** readiness: within 1.5 % of the target (+ one encoder count, sim 1 Dec) for 60 ms (SOFTWARE_PLAN shooterReady) */
    public static final double SHOOTER_READY_TOL = 0.015;
    /**
     * one encoder count of the hub's velocity measurement: 28 counts / rev over a ~50 ms window = 20 counts/s =
     * 42.9 RPM (BioBuzzBot2 BALL_TIMELINE.md "Ready rule", SHOT_SIM.md). A band below this would reject a steady
     * flywheel. BENCH-MEASURE: log getVelocity at a steady 2600 RPM (LR1BenchShooter) and set this to the real jitter
     * (smaller if the hub averages longer).
     */
    public static final double SHOOTER_READY_TOL_ABS_RPM = 20.0 * 60.0 / 28.0;
    // TODO(bench, review 3 #4): readiness from a 0.1 s MEAN speed would tighten the band to ~+-2.3 %, but the mean lags
    // ~50 ms (the limit the review allowed) - decide with the S-cal 50 Hz log whether the jitter really needs the
    // 43 RPM allowance before changing it.
    public static final double SHOOTER_READY_HOLD_S = 0.06;
    /** a ball leaving = flywheel speed dip of more than 3 % while the kicker runs (count OUT) */
    public static final double SHOOTER_DIP_FRAC = 0.03;
    public static final double TEST_SHOOTER_RPM = 2600;
    public static final double TEST_SHOOTER_READY_S = 4.0;    // spin-up 2.26 s to 3000 RPM in the model
    /**
     * Target cap for every OpMode (Shooter subsystem): the SOFTWARE_PLAN shot table tops out at ~3300 RPM and the
     * presets at 3400, so 4000 leaves margin without letting a typo spin the 6000 RPM motor flat out.
     */
    public static final double SHOOTER_MAX_RPM = 4000;
    /** S-cal bench only, with its "allowHigh" switch ON: never above this, and only for BENCH_SHOOTER_HIGH_MAX_ON_S */
    public static final double SHOOTER_BENCH_ABS_MAX_RPM = 5800;
    /** S-cal bench: the flywheel switches itself off after this long ON (press Y again to continue) */
    public static final double BENCH_SHOOTER_MAX_ON_S = 120.0;
    public static final double BENCH_SHOOTER_HIGH_MAX_ON_S = 20.0;

    // ---- kicker (25-4 continuous at 5 V, ~180 RPM free) ----
    public static final double KICKER_FEED_POWER = 1.0;
    /** 10 Dec: the kicker servo was found in POSITION mode; re-programmed to CONTINUOUS it turned backwards -> REVERSE
     *  (every OpMode: positive kicker power = push the ball into the flywheel) */
    public static final boolean KICKER_REVERSED = true;
    public static final double TEST_KICKER_POWER = 0.5;

    // ---- scoop (25-2 position mode; DEPLOYED = lug on the deploy-stop screw, STOWED = DEPLOYED + 170 deg of scoop
    //      = 204 deg of servo the opposite way). START values: set both on the robot with the servo tester. TUNE ----
    public static final double SCOOP_STOW_POS = 0.85;
    public static final double SCOOP_DEPLOY_POS = 0.17;       // 0.85 - 204/300
    public static final double SCOOP_MOVE_S = 0.57;
    /**
     * After a DEPLOY the PWM stays ON this long, then OFF (the scoop rests on the deploy stop). Must be the MEASURED
     * swing time + 0.15 s (LR1 Scoop Jog / a phone video); start 1.0 s. Shorter = the PWM goes off mid-swing and the
     * scoop stops half way. STOW keeps holding (PWM on).
     */
    public static final double SCOOP_PWM_OFF_S = 1.0;

    // ---- indexer back-off before RETRACT (blocker sequence step 1): -3 mm of ball travel ~ 40 ticks ----
    public static final int INDEXER_BACKOFF_TICKS = 40;
    // TODO(robot tuning, review 4 #8): back-off 40 -> ~12 ticks (1 Dec sim) - measure the real back-off travel with 4 balls first
    public static final double INDEXER_BACKOFF_POWER = 0.2;
    /**
     * BlockerSequence BACK_OFF must reach INDEXER_BACKOFF_TICKS within this, else FAULT (blocker never opened).
     * 0.5 s leaves room for a loaded stack (40 ticks at 0.2 power is ~0.1 s free-running). MEASURE on the robot with
     * 4 balls held (BL1 / S2 logs) and keep >= 2 x the slowest real back-off.
     */
    public static final double BLOCKER_BACKOFF_TIMEOUT_S = 0.5;
    /**
     * MotorGuard stall rule for the indexer in matches: SOFTWARE_PLAN's 0.30 is above the LOAD (0.19) and back-off
     * (0.20) powers, so the stall stop would never fire there; 0.15 watches every power the indexer really uses.
     */
    public static final double INDEXER_STALL_POWER = 0.15;

    // ---- Pinpoint (5 Dec: LR1 2 Pinpoint Tuner, inches x 25.4; CAD v13 said +30 / -174 mm) ----
    /** goBILDA convention: X offset = how far LEFT of the tracking centre the X (forward) pod is (left = +) */
    public static final double PINPOINT_X_POD_OFFSET_MM = 2.249709001676304 * 25.4;     // 57.1 mm
    /** goBILDA convention: Y offset = how far FORWARD of the tracking centre the Y (strafe) pod is (forward = +) */
    public static final double PINPOINT_Y_POD_OFFSET_MM = -0.5772279003473718 * 25.4;   // -14.7 mm

    // ---- robot ----
    public static final double ROBOT_MASS_KG = 15.3;          // CAD v13 estimate; weigh it (TEST_PLAN M1)

    /** CSV logs go to /sdcard/lr1 (adb pull /sdcard/lr1) */
    public static final String LOG_DIR = "lr1";
}
