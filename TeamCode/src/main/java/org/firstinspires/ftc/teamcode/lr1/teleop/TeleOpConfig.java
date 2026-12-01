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
    /** the aim looks this far ahead (loop + servo lag): aim += wanted turret rate x lead. TUNE */
    public double turretLeadS = 0.06;
    /** aim trim step per D-pad left / right press (deg) and its limit */
    public double trimStepDeg = 1.0, trimMaxDeg = 10.0;
    /** turret re-zero mode: D-pad jog power (<= Turret.UNZEROED_POWER 0.15; >= TURRET_MIN_POWER so it moves) */
    public double turretJogPower = 0.12;
    /** while a pack check / intake load runs, the aim is clamped this far INSIDE the LOAD RANGE (90 .. 270) */
    public double loadRangeMarginDeg = 5.0;

    // ---- shot gates ----
    /** feed only while the robot is slower than this (in/s); default = the shot table's moving-shot limit */
    public double maxShotSpeedInPerS = ShotTableData.MAX_MOVING_SHOT_SPEED_IN_PER_S;
    /** feed only while the robot turns slower than this (deg/s). TUNE */
    public double maxShotYawRateDegS = 60.0;
    /** feed only while the (virtual-goal) distance is inside the shot table +- this (in) */
    public double tableMarginIn = 3.0;
    /** feed only within this angle of the CELL opening's axis (SCORING_PLAN: at most 35 deg). VERIFY */
    public double maxOffAxisDeg = 35.0;
    /** virtual-goal iterations (2-3 converge for these speeds) */
    public int leadIterations = 3;
    /** shoot-on-move lead on / off (off = aim at the real CELL) */
    public boolean leadEnabled = true;
    /**
     * the flywheel target only moves when the table RPM changed by at least this (RPM): every new target restarts the
     * 60 ms ready gate, so small distance changes while driving must not move it (1.5 % tolerance = ~39 RPM)
     */
    public double rpmUpdateStep = 25.0;
    /** flywheel spins at the table RPM while not shooting (A toggles) */
    public boolean prespinDefault = true;

    // ---- localization fallback ----
    /**
     * localizer unhealthy: the turret holds straight back (180) and the driver aims with the robot body, at
     * {@link #manualRpm}. false = no shooting at all without a healthy pose.
     */
    public boolean manualFallbackEnabled = true;
    public double manualRpm = LR1Config.TEST_SHOOTER_RPM;
    /** heading reset / pose reset: hold the button this long (s) */
    public double holdResetS = 0.5;

    // ---- intake / G407 pack check (TEST_PLAN G407-S1 .. S3: all VERIFY) ----
    public double indexerLoadPower = LR1Config.INDEX_LOAD_POWER;
    public double feedIndexerPower = LR1Config.INDEX_LOAD_POWER;    // = AUTO's FEED power
    public double ejectRollerPower = -0.8;                           // LB held
    /** indexer encoder ticks per mm of ball travel: 145.1 t/rev x 1/(16/24 x 30/40) per shaft-0 rev / ~99 mm. VERIFY */
    public double indexerTicksPerMm = LR1Config.TICKS_1150 / (LR1Config.INDEX_MOTOR_TO_SHAFT1 * LR1Config.INDEX_SHAFT1_TO_SHAFT0) / 99.0;
    /** ball pitch in the stack (mm, SOFTWARE_PLAN: 72 mm per ball) */
    public double ballPitchMm = 72.0;
    /** ball travel from the count edge (shaft-0 nip) to the kicker for the FIRST ball, in pitches. VERIFY */
    public double nipToKickerPitches = 3.6;
    /** stall = |indexer velocity| below this (ticks/s) for {@link #packStallS} (must be < MotorGuard's 0.3 s) */
    public double packStallTicksPerS = 20.0;
    public double packStallS = 0.10;
    /** a run must last this long before a stall counts (start-up) */
    public double packMinRunS = 0.10;
    /** a run that never stalls ends after this; rest between runs */
    public double packMaxRunS = 2.5, packRestS = 0.30;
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
    public double gripThresholdA = 0.30;
}
