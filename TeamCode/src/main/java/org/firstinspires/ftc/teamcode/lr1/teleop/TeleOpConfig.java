package org.firstinspires.ftc.teamcode.lr1.teleop;

import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;
import org.firstinspires.ftc.teamcode.lr1.logic.ShotTableData;

/**
 * Every TeleOp tuning number in one object (an instance, so tests can change it without touching the match values).
 * TUNE / VERIFY = guess until measured on LR1.
 */
public class TeleOpConfig {
    // ---- drive ----
    public double stickDeadband = 0.05;
    /** RB held: precision driving */
    public double slowScale = 0.35;
    /** turn stick scale (full stick = this much turn power) */
    public double turnScale = 0.8;

    // ---- turret aim ----
    public double turretKp = 0.01;                  // power per deg (same as AUTO), TUNE
    /** power per deg/s of wanted turret rate (435 RPM on 2.75:1 = 949 deg/s at power 1), feedforward for yaw / motion */
    public double turretKv = 1.0 / 949.0;
    /**
     * extra control look-ahead: aim += wanted turret rate x this. 0 since review 1 Dec: the aim is already for the
     * predicted RELEASE pose ({@link #releaseLeadS}); TUNE only if the turret lags on the robot
     */
    public double turretLeadS = 0.0;
    /** aim trim step per D-pad left / right press (deg) and its limit */
    public double trimStepDeg = 1.0, trimMaxDeg = 10.0;
    /** while a pack check / intake load runs, the aim is clamped this far INSIDE the LOAD RANGE (TurretMath.clampIntoLoadRange) */
    public double loadRangeMarginDeg = 5.0;
    /**
     * The turret LOAD RANGE the TeleOp / AUTO logic uses: within loadHalfDeg of loadCenterDeg (signed turret degrees).
     * Default = LR1Config's PHYSICAL 90..270 (13 Dec: unreachable with HOME = FRONT +-90 - open question to the coach;
     * change LR1Config, not this, once the hand-off is proven at the front). Tests set it to exercise both cases.
     */
    public double loadCenterDeg = LR1Config.TURRET_LOAD_CENTER_DEG, loadHalfDeg = LR1Config.TURRET_LOAD_HALF_DEG;

    public boolean inLoadRange(double turretDeg) {
        return org.firstinspires.ftc.teamcode.lr1.logic.TurretMath.inLoadRange(turretDeg, loadCenterDeg, loadHalfDeg);
    }

    public double clampIntoLoadRange(double targetDeg) {
        return org.firstinspires.ftc.teamcode.lr1.logic.TurretMath.clampIntoLoadRange(targetDeg, loadRangeMarginDeg,
                loadCenterDeg, loadHalfDeg);
    }

    public String loadRangeText() {
        return org.firstinspires.ftc.teamcode.lr1.logic.TurretMath.loadRangeText(loadCenterDeg, loadHalfDeg);
    }

    /**
     * 13 Dec: can the turret reach the LOAD RANGE at all inside its soft limits (with the slow-zone deadband margin)?
     * false = RB store / SHOOT ALL can never feed (the shipped 90..270 with HOME = FRONT +-90): shown at INIT.
     */
    public boolean loadRangeReachable() {
        double lo = org.firstinspires.ftc.teamcode.lr1.logic.TurretMath.MIN_DEG + loadRangeMarginDeg;
        double hi = org.firstinspires.ftc.teamcode.lr1.logic.TurretMath.MAX_DEG - loadRangeMarginDeg;
        for (double d = lo; d <= hi; d += 0.5) {
            if (inLoadRange(d)) {
                return true;
            }
        }
        return false;
    }

    // ---- shot geometry (review 1 Dec #6) ----
    /**
     * turret axis relative to the Pinpoint tracking centre (forward +, in): CAD y -42 vs -10.5 mm = 31.5 mm BEHIND
     * (LocalizationConfig.TURRET_AXIS_FWD_IN, the same number the camera fix uses). VERIFY
     */
    public double turretAxisFwdIn = org.firstinspires.ftc.teamcode.lr1.localization.LocalizationConfig.TURRET_AXIS_FWD_IN;
    /**
     * ShotTableData distances are "robot centre -> CELL with the robot FACING the CELL, turret axis 42 mm behind the
     * centre" (BioBuzzBot2 docs/SHOT_TABLE.md: axis distance = table distance + 1.6 in). So table distance =
     * turret-axis distance - this.
     */
    public double tableAxisOffsetIn = 42.0 / 25.4;
    /** the ball leaves about this long after the decision (feed + kicker + hood): aim and RPM for that pose. VERIFY */
    public double releaseLeadS = 0.10;
    /** virtual-goal iteration: stop when the goal moves less than this (in), at most {@link #leadIterations} */
    public double leadTolIn = 0.05;

    // ---- shot gates ----
    /** feed only while the robot is slower than this (in/s); default = the shot table's moving-shot limit */
    public double maxShotSpeedInPerS = ShotTableData.MAX_MOVING_SHOT_SPEED_IN_PER_S;
    /** feed only while the robot turns slower than this (deg/s). TUNE */
    public double maxShotYawRateDegS = 60.0;
    /** feed only while the (virtual) table distance is inside the shot table +- this (in); 0 = never a clamped RPM */
    public double tableMarginIn = 0.0;
    /** feed only within this angle of the CELL opening's axis (SCORING_PLAN: at most 35 deg). VERIFY */
    public double maxOffAxisDeg = 35.0;
    /** virtual-goal iterations cap (ShotTableData: converges, 5-10 near the short end) */
    public int leadIterations = 10;
    /** shoot-on-move lead on / off (off = aim at the real CELL) */
    public boolean leadEnabled = true;
    /**
     * the flywheel target only moves when the table RPM changed by at least this (RPM): every new target restarts the
     * 60 ms ready gate, so small distance changes while driving must not move it (1.5 % tolerance = ~39 RPM)
     */
    public double rpmUpdateStep = 25.0;
    /** flywheel spins at the table RPM while not shooting (A toggles); OFF by default (review 1 Dec) */
    public boolean prespinDefault = false;

    // ---- localization fallback ----
    /**
     * localizer unhealthy: the turret holds HOME (the mark, 0 = over the intake) and the driver aims with the robot body, at
     * {@link #manualRpm}. Default false (review 1 Dec): no auto-fire without a healthy pose - robot-centric drive only.
     */
    public boolean manualFallbackEnabled = false;
    public double manualRpm = LR1Config.TEST_SHOOTER_RPM;

    // ---- deliberate holds / "robot still" (review 1 Dec #2 / #4) ----
    /** L3: driver-forward offset */
    public double holdHeadingS = 0.5;
    /** L3 + R3: pose = start mark (robot still) */
    public double holdPoseS = 1.5;
    /** re-zero mode: hold Y with the turret still */
    public double holdZeroS = 1.5;
    /** "turret still" for a zero (deg/s) */
    public double zeroStillDegS = 5.0;
    /** re-zero with an old zero: the old angle must be within this of the mark (deg) */
    public double rezeroMaxCorrectionDeg = 20.0;
    /** "robot still": the measured speed (in/s) and, with a healthy pose, the yaw rate (deg/s) */
    public double stillSpeedInPerS = 2.0, stillYawDegS = 10.0;
    /** "robot still" with no velocity at all (no Pinpoint): the drive sticks idle for this long (s) */
    public double idleNoVelocityS = 0.5;
    /** B (clear faults) at most this often (s) */
    public double clearFaultsEveryS = 2.0;
    /**
     * G407 SINGLE (held 2-3) while intaking: drive power scale for SOFTWARE_PLAN's 0.3 m/s cap (435 RPM, 104 mm wheels
     * = 2.37 m/s free). VERIFY that the robot still moves at this power
     */
    public double singleModeDriveScale = 0.30 / 2.37;

    // ---- intake / G407 pack check (TEST_PLAN G407-S1 .. S3: all VERIFY) ----
    public double indexerLoadPower = LR1Config.INDEX_LOAD_POWER;
    public double feedIndexerPower = LR1Config.INDEX_LOAD_POWER;    // = AUTO's FEED power
    public double ejectRollerPower = -0.8;                           // LB held
    /**
     * DriverMapLogic: RB feeding with the blocker open also runs the rollers IN this gently, so a ball left in their grip
     * (a short RT tap) is carried to the nip and shot before STACK EMPTY can be declared. VERIFY on the robot
     */
    public double feedRollerPower = 0.3;
    /** grip -> nip time of a gripped ball at the rollers' power (STACK EMPTY waits this much roller running). VERIFY */
    public double gripToNipS = 0.3;
    /**
     * independent anchor for DriverMapLogic's learned roller level (round 19): the free-running roller current at
     * feedRollerPower can never be above this (A; scaled with the power for other powers) and the free speed never below
     * rollerFreeSpeedMinFrac of the motor's nominal free speed at that power - a level outside is rejected (a ball
     * pressing the rollers through two calibration pulls cannot become the reference). VERIFY: measure on the bench
     */
    public double rollerFreeAmpsMax = 0.9;
    public double rollerFreeSpeedMinFrac = 0.6;
    /** round 21: the gentle pull's spin-up peak (free + spin-up current from rest) must stay this far below the roller
     * MotorGuard's taper (A) - a taper hides a grip's current */
    public double rollerTaperMarginA = 0.3;
    /** indexer encoder ticks per mm of ball travel: 145.1 t/rev x 1/(16/24 x 30/40) per shaft-0 rev / ~99 mm. VERIFY */
    public double indexerTicksPerMm = LR1Config.TICKS_1150 / (LR1Config.INDEX_MOTOR_TO_SHAFT1 * LR1Config.INDEX_SHAFT1_TO_SHAFT0) / 99.0;
    /** ball pitch in the stack (mm, SOFTWARE_PLAN: 72 mm per ball) */
    public double ballPitchMm = 72.0;
    /** ball travel from the count edge (shaft-0 nip) to the kicker for the FIRST ball, in pitches. VERIFY */
    public double nipToKickerPitches = 3.6;
    /** stall = |indexer velocity| below this (ticks/s) for {@link #packStallS} (must be < MotorGuard's 0.3 s) - the
     *  old IntakeControl pack rule and the back-off DIRECTION test (DriverMapLogic) */
    public double packStallTicksPerS = 20.0;
    /**
     * 11 Dec: the indexer is STILL below this |velocity| (ticks/s) - every still / moving decision of the gate and the
     * pack rule of RED / BLUE / MANUAL (a parked indexer reads -20 / 0 / +20, so 20 never read still)
     */
    public double idxStillTicksPerS = LR1Config.INDEXER_STILL_TPS;
    public double packStallS = 0.10;
    /** a run must last this long before a stall counts (start-up) */
    public double packMinRunS = 0.10;
    /** a run that never stalls ends after this; rest between runs */
    public double packMaxRunS = 2.5, packRestS = 0.30;
    /** an "empty" run counts as confirmed only if it averaged at least this share of the LOAD free speed. VERIFY */
    public double emptyFreeFrac = 0.7;
    /** held 0 (no stack to stall): free running this long with no count edge = pack reading 0 for now. VERIFY */
    public double packEmptyS = 0.30;
    /** a "count edge" with a bigger speed drop than this is the stack stalling, not a ball entering */
    public double edgeMaxDipFrac = 0.5;

    // ---- current reads (each one is a hub command ~2 ms) ----
    /** turret current: every loop in the slow zone, else every Nth loop */
    public int turretAmpsEvery = 5;
    public int batteryEvery = 10;
    /** telemetry is built every Nth loop */
    public int telemetryEvery = 4;

    // ---- scoop ----
    /** two presses of Y within this = scoop deploy / stow */
    public double scoopDoublePressS = 0.45;

    // ---- count edge / grip detectors (CurrentStepDetector) - VERIFY with G407-S2 ----
    public double edgeThresholdA = 0.25;
    /** also DriverMapLogic's grip detector (self-referenced) - at the gentle feedRollerPower 0.3 too: VERIFY the step */
    public double gripThresholdA = 0.30;
    /** a grip step bigger than this = two balls side by side (G407: at held 3 that is a reject). VERIFY G407-S2 */
    public double gripTwoBallA = 0.80;
    /** a grip counts as "active" (scoop must not move) for this long (s) */
    public double gripActiveS = 0.6;
}
