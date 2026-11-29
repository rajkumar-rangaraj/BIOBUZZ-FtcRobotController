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
    public static final String FL = "fl";            // CH m0, 435 RPM, reversed
    public static final String BL = "bl";            // CH m1, 435 RPM, reversed
    public static final String TURRET = "turret";    // CH m2, 435 RPM on the turret kit
    public static final String SHOOTER = "shooter";  // CH m3, 6000 RPM, belt 1:1 to the flywheel
    public static final String FR = "fr";            // EH m0, 435 RPM
    public static final String BR = "br";            // EH m1, 435 RPM
    public static final String INDEXER = "indexer";  // EH m2, 1150 RPM, BRAKE
    public static final String ROLLERS = "rollers";  // EH m3, 1150 RPM

    // ---- servos (one per 2 A port pair: the other port of the pair stays EMPTY) ----
    public static final String KICKER = "kicker";    // CH s0, 25-4 in CONTINUOUS mode -> "Continuous Rotation Servo"
    public static final String SCOOP = "scoop";      // CH s2, 25-2 position mode -> "Servo"
    public static final String BLOCKER = "blocker";  // EH s0, 25-2 position mode -> "Servo"

    // ---- I2C ----
    public static final String PINPOINT = "pinpoint"; // CH I2C 0, goBILDA Pinpoint

    public static final String[] MOTORS = {FL, BL, TURRET, SHOOTER, FR, BR, INDEXER, ROLLERS};
    public static final String[] SERVOS = {KICKER, SCOOP, BLOCKER};

    /** planned port per name, shown by the system check: "CH m0" = Control Hub motor 0, "EH s0" = Expansion Hub servo 0 */
    public static String plannedPort(String name) {
        switch (name) {
            case FL: return "CH m0";
            case BL: return "CH m1";
            case TURRET: return "CH m2";
            case SHOOTER: return "CH m3";
            case FR: return "EH m0";
            case BR: return "EH m1";
            case INDEXER: return "EH m2";
            case ROLLERS: return "EH m3";
            case KICKER: return "CH s0";
            case SCOOP: return "CH s2";
            case BLOCKER: return "EH s0";
            case PINPOINT: return "CH I2C 0";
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

    // ---- indexer drive (v12.1): motor 16T -> 24T HTD to shaft 1; GT2 30T (shafts 1, 3, Gecko 32) / 40T (shafts 0, 2, 4) ----
    public static final double INDEX_MOTOR_TO_SHAFT1 = 16.0 / 24.0;   // 1150 -> 767 RPM
    public static final double INDEX_SHAFT1_TO_SHAFT0 = 30.0 / 40.0;  // 767 -> 575 RPM
    public static final double INDEX_LOAD_POWER = 0.19;               // SOFTWARE_PLAN "Speeds": ~0.18 m/s ball speed

    // ---- turret (v12.1 / v13): never above this ----
    public static final double TURRET_POWER_CAP = 0.35;

    // ---- servo PWM range for goBILDA 2000-series servos: 500 .. 2500 us = the full 300 deg in position mode ----
    public static final double GOBILDA_PWM_MIN_US = 500;
    public static final double GOBILDA_PWM_MAX_US = 2500;
    public static final double SERVO_RANGE_DEG = 300.0;

    // ---- blocker (v12.1): crank 15 deg = BLOCK, 150 deg = RETRACT; 135 deg of crank = 0.45 of the servo range ----
    public static final double BLOCKER_BLOCK_POS = 0.30;      // START values: set both on the robot (BL1 OpMode)
    public static final double BLOCKER_RETRACT_POS = 0.75;
    public static final double BLOCKER_DWELL_S = 0.71;        // kick only >= 0.71 s after RETRACT
    public static final double BLOCKER_CRANK_R_M = 0.0273;    // crank pin radius = BL0 string radius
    public static final double BLOCKER_BACKDRIVE_MAX_NM = 0.06;

    // ---- shooter (sim/shot_dynamics, SHOT_SIM.md) ----
    public static final double[] SHOOTER_RPM_PRESETS = {2442, 2600, 2700, 2838, 3000, 3200, 3400};

    /** CSV logs go to /sdcard/FIRST/lr1 (adb pull /sdcard/FIRST/lr1) */
    public static final String LOG_DIR = "lr1";
}
