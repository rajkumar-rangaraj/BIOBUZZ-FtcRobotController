package org.firstinspires.ftc.teamcode.lr1.teleop;

import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;
import org.firstinspires.ftc.teamcode.lr1.logic.DipDetector;
import org.firstinspires.ftc.teamcode.lr1.logic.ManualFeed;
import org.firstinspires.ftc.teamcode.lr1.logic.ReadyGate;
import org.firstinspires.ftc.teamcode.lr1.logic.TurretMath;

import java.util.Locale;

/**
 * The brain of "LR1 TeleOp MANUAL (backup)", pure Java (unit tested): everything by hand, no pose, no auto-aim. 6 Dec:
 * the COMMON button map - the same button does the same job as in LR1 TeleOp RED / BLUE ({@link DriverMapLogic})
 * wherever MANUAL has that job:
 * <pre>
 * left stick / right stick X    drive (always ROBOT-centric: stick up = robot front) / turn; HOLD L3 = slow
 * D-pad (hold)                  85 % ({@link DpadDrive}, robot-centric) + right stick X turn; release = ramp to 0
 *                               over 0.3 s (the left stick takes over at once); B / BACK / START = 0 at once
 * RT / LT (hold)                intake IN / OUT
 * RB (hold, flywheel OFF)       indexer IN (store, blocker closed)
 * RB TAP (flywheel ON)          7 Dec: SHOOT ALL - back-off, blocker opens, the indexer feeds by itself (10 Dec: it
 *                               starts only at speed, then runs NON-STOP with the kicker through the per-ball dips)
 *                               until the stack is empty (dips + forward travel; no
 *                               encoder travel: no ball for {@value #NO_DIP_FEED_S} s of feeding) or {@value #VOLLEY_MAX_S}
 *                               s after the tap, then the blocker closes. RB again or B = stop. A press made with the
 *                               flywheel off never becomes a volley; no store at all with the flywheel ON (review)
 * KICKER                        7 Dec: runs BY ITSELF whenever the flywheel is at speed (>= 95 %, settled, not
 *                               recovering from a dip) - no button; a ball resting on it (held ball 1) launches then.
 *                               10 Dec: during a SHOOT ALL feed it keeps running with the indexer through the dips
 * LB (hold)                     indexer OUT
 * X                             flywheel ON at the selected preset (the turret stays where it is)
 * B                             flywheel OFF + turret stop + clear faults (and stops SHOOT ALL)
 * A                             scoop OUT / IN (one press; the first press = OUT)
 * Y                             clear faults
 * MANUAL only:  R3              RPM preset NEAR -> MID -> FAR -> NEAR
 *               HOLD BACK + D-pad left / right   turret by hand: inside the soft limits 10..350 deg (with a margin)
 *                                                when the zero was carried (TurretZeroMemory), else +-{@value
 *                                                #TURRET_RANGE_DEG} deg from INIT; only a NEW D-pad press made with
 *                                                BACK held jogs (a drive press stays a drive press); encoder watchdog
 * START                         nothing in MANUAL (RED / BLUE: switch the target CELL)
 * </pre>
 * Inputs: {@link TeleOpLogic.Inputs} with {@code turretZeroed} = the zero was carried (then {@code turretDeg} = the
 * ABSOLUTE turret angle, TurretMath), else {@code turretDeg} = the angle FROM INIT (NaN = no turret).
 */
public class ManualLogic {
    public static final double[] RPM_PRESETS = {2600, 2750, 2880};
    public static final String[] PRESET_NAMES = {"NEAR", "MID", "FAR"};
    public static final double COLLECT_POWER = 0.8, EJECT_POWER = 0.6, PACK_POWER = 0.4, UNJAM_POWER = 0.4;
    public static final double TURRET_POWER = 0.25, TURRET_RANGE_DEG = 120.0, TURRET_TRIP_S = 0.25;
    /** with a carried zero: stay this far inside TurretMath's soft limits (10..350) */
    public static final double TURRET_LIMIT_MARGIN_DEG = 5.0;
    /** encoder watchdog (8 Dec bug bash BB04 #1): powered this long with less than this much motion = trip */
    public static final double TURRET_ENC_S = 0.3, TURRET_ENC_DEG = 3.0;
    public static final double FLYWHEEL_OK_FRACTION = 0.95;
    /**
     * 10 Dec: a SHOOT ALL feed that started at speed pauses only below this fraction of the target (two stacked ball
     * dips are about 13 %) and goes on at {@link #FEED_RESUME_FRACTION} - no settle, no dip re-arm
     */
    public static final double FEED_HOLD_FRACTION = 0.85, FEED_RESUME_FRACTION = 0.90;
    /** RB store needs the flywheel measured below this (RPM) as well as commanded off (review 10 Dec) */
    public static final double STORE_MAX_RPM = 300;
    /** the flywheel counts as "not turning" (shooter not connected?) after this long below 10 % of its target */
    public static final double FLYWHEEL_DEAD_S = 2.0;
    /** SHOOT ALL: a volley ends at most this long after its RB tap (absolute: waiting for speed / paused counts too) */
    public static final double VOLLEY_MAX_S = 8.0;
    /** SHOOT ALL: this much FEEDING time (indexer pushing, flywheel at speed) without a dip = the stack is empty */
    public static final double NO_DIP_FEED_S = 1.5;
    /** the kicker needs the flywheel at speed this long IN A ROW (s; restarts on a low reading / dip / new preset) */
    public static final double IN_BAND_S = 0.15;
    /** after a dip the kicker waits for the speed to come back (DipDetector re-armed), at most this long (s) */
    public static final double DIP_RECOVER_MAX_S = 1.0;

    public final TeleOpConfig cfg;
    public final ManualFeed feed = new ManualFeed();
    private final DipDetector dips = new DipDetector();
    private boolean volley = false, rbStart = false, rbNoStore = false, kickOk = false, volleyEndPending = false;
    /** SHOOT ALL: the feed started at speed in this FEED phase - it now runs continuously (no pause per dip) */
    private boolean volleyFeeding = false, feedLow = false;
    /** last loop: LB reversed the indexer while the gate was held open */
    private boolean reversedLast = false;
    private double volleyDeadline = Double.POSITIVE_INFINITY, inBandSince = Double.NaN, bandTarget = 0;
    private double noDipFeedS = 0, emptyTicks = 0, emptyMax = Double.NaN, dipT = -1e9;
    private double lastKicker = 0, lastT = Double.NaN, lastFeedIdx = 0, feedOnSince = Double.NaN;
    private int shots = 0;
    private String volleyEnd = null;
    public final ScoopControl scoop;
    private final TeleOpLogic.Outputs out = new TeleOpLogic.Outputs();
    private TeleOpLogic.Inputs last = null;
    private boolean flywheelOn = false, turretTripped = false, atSpeed = false;
    private final DpadDrive dpadDrive = new DpadDrive();
    private TeleOpLogic.Inputs lastIn = null;
    private boolean packed = false;
    private double packedT = -1e9, idxRunSince = Double.NaN, idxStallSince = Double.NaN;
    private boolean dpadForDrive = false, dpadForTurret = false, lastDpadDrive = false, lastRetract = false, shooterFaultSeen = false;
    private double closedT = -1e9;
    private boolean closePending = false;
    private int preset = 0;
    private double turretRefDeg = Double.NaN, turretRefT = Double.NaN;
    private String turretTripWhy = "";
    /** review: an encoder trip disables the jog for the rest of this OpMode (Y clears the trip, never this) */
    private boolean turretEncoderDead = false;
    private double turretHighSince = Double.NaN, flyLowSince = Double.NaN, target = 0;
    private String btnKey = null, btnText = "";

    public ManualLogic(TeleOpConfig cfg) {
        this.cfg = cfg;
        this.scoop = new ScoopControl(cfg);
        scoop.doublePress = false;
        scoop.assumeStowed();
    }

    /**
     * @param turretAmps the turret current read this loop (NaN = not read; read it when the last output's
     *                   {@code readTurretAmps} was true)
     */
    public TeleOpLogic.Outputs update(TeleOpLogic.Inputs in, double turretAmps) {
        TeleOpLogic.Outputs o = out;
        o.warnings.clear();
        o.rumbleMs = 0;
        o.clearFaults = false;
        o.rearmShooter = false;
        o.scoop = ScoopControl.Cmd.NONE;
        double t = in.t;
        if (last == null) {
            last = copy(in);                               // held from INIT: no press until released
        }
        boolean live = !in.start;                          // START + A / B = Driver Station chords
        boolean rt = live && in.rt > 0.5, lt = live && in.lt > 0.5, rb = live && in.rb, lb = live && in.lb;
        boolean turretChord = live && in.back;
        boolean anyDpad = in.up || in.down || in.left || in.right;
        // a D-pad press used by the turret chord stays the turret's until it is physically released (letting go of
        // BACK first must not turn a held D-pad left into a full-speed drive)
        // ... and (8 Dec bug bash BB03 #5) a press that started as a DRIVE press stays one: BACK pressed during a dash
        // stops the dash but never jogs the turret - only a NEW press made with BACK held does
        if (!anyDpad) {
            dpadForTurret = false;
            dpadForDrive = false;
        } else if (turretChord && !dpadForDrive) {
            dpadForTurret = true;
        } else if (!turretChord && !dpadForTurret) {
            dpadForDrive = true;
        }
        boolean dpad = live && !turretChord && !dpadForTurret && anyDpad;
        boolean shooterOk = in.hasShooter && in.shooterFault == null;
        boolean canShoot = shooterOk && in.hasKicker && in.hasBlocker && in.hasIndexer && in.indexerFault == null;

        // 8 Dec: a NEW shooter fault takes the "Last button" line with its diagnosis (Y re-arms the guard)
        lastIn = in;
        if (in.shooterFault != null && !shooterFaultSeen) {
            button("SHOOTER FAULT", shooterFaultText(in));
        }
        shooterFaultSeen = in.shooterFault != null;

        // ---------- taps ----------
        if (live && pressed(in.x, last.x)) {
            flywheelOn = true;
            o.rumbleMs = 150;
            button("X", "flywheel ON");                    // the reason it cannot spin is added below
        }
        if (live && pressed(in.b, last.b)) {
            dpadDrive.stop();                              // 8 Dec: the D-pad part stops at once (no release ramp)
            flywheelOn = false;
            o.rumbleMs = 150;
            if (volley) {
                endVolley("stopped by B");
            }
            button("B", "flywheel OFF, turret stop, " + clearFaults(o, false));
        }
        // 7 Dec: RB TAP = SHOOT ALL with the flywheel on; RB again = stop (the stop press stores nothing either).
        // Store vs shoot is decided on the press itself: a press that started as a store stays a store until released
        if (live && pressed(in.rb, last.rb)) {
            if (volley) {
                endVolley("stopped by RB");
                rbNoStore = true;
                o.rumbleMs = 150;
            } else {
                rbStart = true;
                volleyEnd = null;
            }
        }
        if (!in.rb) {
            rbStart = false;
            rbNoStore = false;
        }
        if (live && pressed(in.y, last.y)) {
            button("Y", clearFaults(o, true));
        }
        if (live && pressed(in.r3, last.r3)) {
            preset = (preset + 1) % RPM_PRESETS.length;
            button("R3", String.format(Locale.US, "RPM preset %s %.0f%s", PRESET_NAMES[preset], RPM_PRESETS[preset],
                    flywheelOn ? "" : " (X = flywheel ON)"));
        }
        if (live && pressed(in.l3, last.l3)) {
            button("L3", "SLOW drive while held");
        }
        if (live && pressed(in.back, last.back)) {
            button("BACK", "MANUAL is always ROBOT-centric (stick up = robot front); HOLD BACK + D-pad left / right"
                    + " = turret by hand");
        }
        if (pressed(in.start, last.start)) {
            button("START", "nothing in MANUAL (RED / BLUE: switch the target CELL)");
        }
        if (dpad && (!(last.up || last.down || last.left || last.right) || !lastDpadDrive)) {
            button("D-pad", "drive 85 %, right stick turns (release = 0.3 s ramp to stop)");
        }

        // ---------- drive (robot-centric) ----------
        // 8 Dec: D-pad = 85 % + right stick X turn; release = 0.3 s ramp (the left stick takes over); a chord that
        // takes the D-pad (BACK = turret, START) stops it at once
        if (!live || (anyDpad && !dpad)) {
            dpadDrive.stop();
        }
        boolean leftStick = DriveMath.deadband(in.lx, cfg.stickDeadband) != 0
                || DriveMath.deadband(in.ly, cfg.stickDeadband) != 0;
        dpadDrive.update(t, dpad && in.up, dpad && in.down, dpad && in.left, dpad && in.right, anyDpad, leftStick);
        if (dpadDrive.engaged()) {
            double[] p = dpadDrive.powers(in.rx, false, Double.NaN, Double.NaN, cfg);
            System.arraycopy(p, 0, o.drive, 0, 4);
        } else {
            double[] d = DriveMath.drive(in.lx, in.ly, in.rx, false, Double.NaN, 0, live && in.l3, cfg);
            System.arraycopy(d, 0, o.drive, 0, 4);
        }

        // ---------- flywheel ----------
        target = flywheelOn && shooterOk ? RPM_PRESETS[preset] : 0;
        o.shooterRpm = target;
        // 8 Dec bug bash (BB03 #3): the same two-sided band as RED / BLUE (no overlap between the presets)
        atSpeed = target > 0 && ReadyGate.shooterInBand(in.shooterRpm, target);
        if (target > 0 && !(in.shooterRpm >= 0.1 * target)) {
            if (Double.isNaN(flyLowSince)) {
                flyLowSince = t;
            }
        } else {
            flyLowSince = Double.NaN;
        }
        boolean flywheelDead = !Double.isNaN(flyLowSince) && t - flyLowSince >= FLYWHEEL_DEAD_S;
        // a ball out = a credible dip while the kicker ran; the kicker waits for the speed to come back after it
        double rawDt = Double.isNaN(lastT) ? 0 : Math.max(0, t - lastT);
        lastT = t;
        boolean dip = dips.update(t, in.shooterRpm, lastKicker != 0, target > 0 ? target : Double.NaN) && target > 0;
        if (dip) {
            shots++;
            dipT = t;
            noDipFeedS = 0;
            emptyTicks = 0;
            emptyMax = Double.NaN;
        }
        boolean recovered = dips.armed() || t - dipT >= DIP_RECOVER_MAX_S;
        // continuous time at speed: restarts on a low / invalid reading, a dip or a new target (preset)
        if (!atSpeed || dip || target != bandTarget) {
            inBandSince = Double.NaN;
        } else if (Double.isNaN(inBandSince)) {
            inBandSince = t;
        }
        bandTarget = target;
        boolean settled = !Double.isNaN(inBandSince) && t - inBandSince >= IN_BAND_S - 1e-9;
        // KICKER (7 Dec): by itself whenever the flywheel is at speed and settled - never before, not in a dip
        kickOk = canShoot && atSpeed && settled && dips.baselineValid() && !dip && recovered;

        // ---------- scoop (A; not while RB / LB / RT is held for a deploy, not while the blocker is out) ----------
        ScoopControl.Cmd adv = scoop.advance(t);
        boolean aPress = live && pressed(in.a, last.a);
        boolean press = aPress && in.hasScoop;
        if (aPress && !in.hasScoop) {
            button("A", "can't: scoop not configured (servo 'scoop' in the Driver Station config)");
        }
        if (press && scoop.state() == ScoopControl.State.STOWED && (rb || lb || rt)) {
            press = false;
            button("A", "can't put the scoop OUT: release RB / LB / RT first");
        }
        ScoopControl.Cmd cmd = scoop.update(t, press, 0, feed.state() != ManualFeed.State.IDLE, true, false);
        if (press) {
            button("A", cmd == ScoopControl.Cmd.DEPLOY ? "scoop OUT (down)" : cmd == ScoopControl.Cmd.STOW
                    ? "scoop IN (up)" : "can't: " + scoop.refused().replace("SCOOP: ", ""));
        }
        o.scoop = cmd != ScoopControl.Cmd.NONE ? cmd : adv;
        boolean scoopBusy = scoop.moving() || o.scoop == ScoopControl.Cmd.DEPLOY || o.scoop == ScoopControl.Cmd.STOW;

        // ---------- feed / shoot (kicker + indexer FIRST, blocker LAST - the OpMode's write order) ----------
        // SHOOT ALL: an RB PRESS with the flywheel ON starts a volley (a press made with it off stays a store until
        // released - X does not turn it into a volley); the feed sequence
        // starts once the flywheel is at speed and runs by itself until the stack is empty / RB again / B / a fault /
        // the cap. Flywheel OFF (or no shooter / kicker / blocker): RB stores (indexer IN, blocker closed).
        // (a new shoot sequence never starts while the scoop swings; the scoop itself refuses while the feed runs)
        // ... nor while the blocker is still getting down after a close (no reopen within CLOSE_S of the close command)
        if (rbStart && rb && !lb && flywheelOn && canShoot && !volley) {
            volley = true;
            rbNoStore = true;                               // a SHOOT press never stores, until released
            volleyDeadline = t + VOLLEY_MAX_S;              // absolute: also while it waits for speed / is paused
            noDipFeedS = 0;
            emptyTicks = 0;
            emptyMax = Double.NaN;
            volleyEnd = null;
            o.rumbleMs = Math.max(o.rumbleMs, 100);
        }
        rbStart = false;                                    // only the press loop itself decides store vs shoot
        // STACK EMPTY by forward indexer travel beyond the highest position since the last dip (rocking adds
        // nothing), judged on the interval that just ended under LAST loop's feed command (this loop's reading and
        // elapsed time belong to it) and BEFORE the cutoffs below. The feeding-time fallback counts only powered
        // time since the last confirmed advance (no / a dead encoder)
        // (only time the indexer really got forward power: in.idxSent = what ProtectedMotor sent last loop - 0 while its
        // guard is OFF / retrying)
        if (volley && lastFeedIdx > 0 && in.idxSent > 0 && !dip) {
            boolean advanced = false;
            if (Double.isFinite(in.idxTicks)) {
                if (Double.isNaN(emptyMax)) {
                    emptyMax = in.idxTicks;
                } else if (in.idxTicks > emptyMax) {
                    emptyTicks += in.idxTicks - emptyMax;
                    emptyMax = in.idxTicks;
                    advanced = true;
                }
            }
            // only from the real forward write on (feedWritten; unreported = from the last loop)
            double from = Double.isNaN(feedOnSince) ? t - rawDt : Math.max(t - rawDt, feedOnSince);
            noDipFeedS = advanced ? 0 : noDipFeedS + Math.max(0, t - from);
        }
        if (volley && !flywheelOn) {
            endVolley("flywheel off");
        } else if (volley && (!canShoot || in.rollerFault != null || turretTripped)) {
            // ANY fault ENDS the volley: clearing it (Y / B) never resumes it - only a fresh RB tap does
            endVolley("can't shoot (fault / not configured)");
        } else if (volley && feed.state() == ManualFeed.State.FEED && emptyTicks >= emptyTravelTicks()) {
            endVolley("STACK EMPTY");
        } else if (volley && feed.state() == ManualFeed.State.FEED && noDipFeedS >= NO_DIP_FEED_S) {
            endVolley(String.format(Locale.US, "STACK EMPTY (no ball for %.1f s of feeding)", NO_DIP_FEED_S));
        } else if (volley && t >= volleyDeadline) {
            endVolley(String.format(Locale.US, "max time %.0f s", VOLLEY_MAX_S));
        }
        boolean settlingBefore = t - closedT < ManualFeed.CLOSE_S;
        boolean shootHeld = volley
                && (feed.state() != ManualFeed.State.IDLE || (kickOk && !scoopBusy && !settlingBefore));
        boolean feedMoving = dip || (Double.isFinite(in.idxVel) && Math.abs(in.idxVel) >= cfg.packStallTicksPerS);
        // review 10 Dec: gate HELD OPEN (feed seen moving, e.g. a noisy encoder) - LB may reverse the indexer (kicker
        // stays off in CLOSING); while it reverses the feed counts as moving, so the still check restarts on release
        boolean heldOpenReverse = lb && !rb && feed.state() == ManualFeed.State.CLOSING && feed.heldOpen();
        feedMoving |= heldOpenReverse;
        if (!in.idxValid) {
            feedMoving = true;                              // a failed bulk read is no still sample: the window restarts
        }
        if (reversedLast && !heldOpenReverse) {
            feed.restartStill(t);                           // the still window starts at this loop's zero write
        }
        // 10 Dec (driver): SHOOT ALL feeds CONTINUOUSLY - the at-speed check (kickOk) gates only the START of the feed
        // (the first FEED loop); from then on indexer + kicker keep running through every ball's flywheel dip until
        // the volley ends (STACK EMPTY / RB / B / flywheel off / fault / cap) or LB is held (LB re-arms the check)
        if (!volley || lb || feed.state() != ManualFeed.State.FEED) {
            volleyFeeding = false;
            feedLow = false;
        }
        if (volleyFeeding) {
            // the one pause left: a flywheel far below its target (sag / overload) - not a ball's dip (about 7 %)
            double frac = target > 0 && Double.isFinite(in.shooterRpm) ? in.shooterRpm / target : 0;
            feedLow = frac < FEED_HOLD_FRACTION || (feedLow && frac < FEED_RESUME_FRACTION);
        }
        boolean nonStop = volleyFeeding && !feedLow;
        feed.update(t, shootHeld, (kickOk || nonStop) && !lb, feedMoving, in.idxT);
        if (volley && !lb && feed.state() == ManualFeed.State.FEED && feed.indexer > 0) {
            volleyFeeding = true;
        }
        // the blocker was just commanded closed: no indexer either way until it has had CLOSE_S to get down
        if (lastRetract && !feed.blockerRetract) {
            closedT = t;                                    // provisional: blockerWritten() moves it to the real write
            closePending = true;
        }
        lastRetract = feed.blockerRetract;
        boolean blockerSettling = t - closedT < ManualFeed.CLOSE_S;
        double idx = feed.indexer;
        if (heldOpenReverse && feed.state() == ManualFeed.State.CLOSING) {
            idx = -UNJAM_POWER;
        }
        if (feed.state() == ManualFeed.State.IDLE) {
            // store (0.4 into the CLOSED gate) only with the flywheel commanded OFF AND measured below STORE_MAX_RPM
            // (review 10 Dec: B zeroes the target, not the wheel); an invalid speed reading = no store. No shooter
            // configured = no flywheel to fear
            boolean spunDown = !in.hasShooter
                    || (Double.isFinite(in.shooterRpm) && Math.abs(in.shooterRpm) < STORE_MAX_RPM);
            boolean store = rb && !lb && !rbNoStore && target <= 0 && spunDown;
            idx = blockerSettling ? 0 : store ? PACK_POWER : lb && !rb ? -UNJAM_POWER : 0;
        }
        boolean idxOk = in.hasIndexer && in.indexerFault == null;
        if (!idxOk || scoopBusy) {
            idx = 0;
        }
        idx = packRule(t, idx, in.idxVel, feed.state() == ManualFeed.State.IDLE && idx > 0);
        o.indexer = idx;
        reversedLast = heldOpenReverse;
        o.readIndexerAmps = idx != 0;
        // the kicker stops for the whole CLOSING and the settle after it (the blocker never moves on a moving kicker),
        // and while LB pauses a volley (review 10 Dec: no launch from a paused volley)
        o.kicker = (kickOk || nonStop) && !scoopBusy && feed.state() != ManualFeed.State.CLOSING
                && !blockerSettling && !(volley && lb) ? feed.kickerPower : 0;
        o.blockerRetract = feed.blockerRetract;
        lastFeedIdx = volley && feed.state() == ManualFeed.State.FEED ? idx : 0;   // applies until the next loop
        lastKicker = o.kicker;

        // ---------- collector ----------
        boolean rollersOk = in.hasRollers && in.rollerFault == null && !scoopBusy;
        o.rollers = !rollersOk || (rt && lt) ? 0 : rt ? COLLECT_POWER : lt ? -EJECT_POWER : 0;
        o.readRollerAmps = o.rollers != 0;

        // ---------- turret by hand: HOLD BACK + D-pad right / left, +-120 deg from INIT, current cut-off ----------
        double rel = in.turretDeg;
        boolean jog = turretChord && dpadForTurret;
        double tp = jog && in.right && !in.left ? TURRET_POWER : jog && in.left && !in.right ? -TURRET_POWER : 0;
        boolean turretAsked = tp != 0;
        double hi = in.turretZeroed ? TurretMath.MAX_DEG - TURRET_LIMIT_MARGIN_DEG : TURRET_RANGE_DEG;
        double lo = in.turretZeroed ? TurretMath.MIN_DEG + TURRET_LIMIT_MARGIN_DEG : -TURRET_RANGE_DEG;
        if (!Double.isFinite(rel) || (rel >= hi && tp > 0) || (rel <= lo && tp < 0)) {
            tp = 0;
        }
        if (Double.isFinite(turretAmps) && turretAmps > LR1Config.TURRET_LIMIT_AMPS) {
            if (Double.isNaN(turretHighSince)) {
                turretHighSince = t;
            } else if (t - turretHighSince >= TURRET_TRIP_S) {
                turretTripped = true;
                turretTripWhy = "TURRET CURRENT TRIP";
            }
        } else {
            turretHighSince = Double.NaN;
        }
        if (turretTripped || turretEncoderDead || in.b || !in.hasTurret) {
            tp = 0;
        }
        // encoder watchdog: powered TURRET_ENC_S with < TURRET_ENC_DEG of motion = a dead E-TUR (the limit above would
        // never be reached: the cable would wrap) - trip, Y clears
        if (tp == 0 || !Double.isFinite(rel)) {
            turretRefDeg = Double.NaN;
        } else if (Double.isNaN(turretRefDeg) || Math.abs(rel - turretRefDeg) >= TURRET_ENC_DEG) {
            turretRefDeg = rel;
            turretRefT = t;
        } else if (t - turretRefT >= TURRET_ENC_S) {
            turretTripped = true;
            turretEncoderDead = true;
            turretTripWhy = "TURRET ENCODER? no counts while powered - check E-TUR";
            turretRefDeg = Double.NaN;
            tp = 0;
        }
        o.turretPower = tp;
        o.readTurretAmps = tp != 0;
        if (turretAsked) {
            button("BACK + D-pad", !in.hasTurret ? "can't: turret not configured" : turretEncoderDead && !turretTripped
                    ? "can't: turret ENCODER fault - no jog in this OpMode (fix E-TUR, re-zero: main TeleOp INIT HOLD X)"
                    : turretTripped
                    ? "can't: " + turretTripWhy + " - tap Y" : !Double.isFinite(rel) ? "can't: no turret angle"
                    : tp == 0 ? (in.turretZeroed ? String.format(Locale.US,
                    "can't: turret at its %.0f..%.0f deg limit (cable loop)", lo, hi) : String.format(Locale.US,
                    "can't: turret at the +-%.0f deg limit (cable loop)", TURRET_RANGE_DEG))
                    : String.format(Locale.US, in.turretZeroed ? "turret %s, %.0f deg" : "turret %s, %+.0f deg from INIT",
                    tp > 0 ? "RIGHT" : "LEFT", rel));
        }

        // ---------- "Last button": refreshed while it matters ----------
        String noShoot = !in.hasShooter ? "shooter not configured" : in.shooterFault != null
                ? shooterFaultText(in) : !in.hasKicker ? "kicker not configured" : !in.hasBlocker
                ? "blocker not configured" : !in.hasIndexer ? "indexer not configured" : in.indexerFault != null
                ? "indexer JAM (Y / B clears)" : null;
        String speed = String.format(Locale.US, "%.0f / %.0f RPM", in.shooterRpm, target);
        if ("X".equals(btnKey) && flywheelOn) {
            btnText = "flywheel ON " + PRESET_NAMES[preset] + (!shooterOk ? " - can't spin: " + noShoot
                    : flywheelDead ? " - not turning (" + speed + "): shooter not connected?"
                    : kickOk ? " - AT SPEED, kicker running (" + speed + ")"
                    : atSpeed ? " - READY (" + speed + ")" : " - spinning up (" + speed + ")");
        }
        // a held button rewrites the line only from its own press on (a later press of another button stays shown)
        String trig = rt ? "RT" : "LT";
        if ((rt || lt) && (trig.equals(btnKey) || (rt ? !(last.rt > 0.5) : !(last.lt > 0.5)))) {
            button(trig, !in.hasRollers ? "can't: rollers not configured" : in.rollerFault != null
                    ? "can't: rollers JAM - release, tap Y or B" : scoopBusy ? "waits: scoop moving"
                    : rt && lt ? "RT + LT: nothing" : rt ? "intake IN" : "intake OUT");
        }
        if (lb && !rb && ("LB".equals(btnKey) || !last.lb)) {
            button("LB", !in.hasIndexer ? "can't: indexer not configured" : in.indexerFault != null
                    ? "can't: indexer JAM - release LB, tap Y or B" : scoopBusy ? "waits: scoop moving"
                    : idx < 0 ? "indexer OUT" : blockerSettling ? "waits: blocker just closed" : "waits: blocker closing");
        }
        if ((rb && !last.rb) || ("RB".equals(btnKey) && (rb || volley || volleyEndPending))) {
            button("RB", rbText(in, lb, scoopBusy, blockerSettling, flywheelDead, noShoot, speed, idx));
            volleyEndPending = false;
        }

        // ---------- warnings ----------
        if (feed.heldOpen()) {
            o.warnings.add("GATE HELD OPEN: feed still moving - closes by itself once still (indexer + kicker off)");
        }
        if (in.shooterFault != null) {
            o.warnings.add(in.shooterFault + " (Y / B clears)");
        }
        if (in.indexerFault != null) {
            o.warnings.add(in.indexerFault + " (release RB / LB, Y / B clears)");
        }
        if (in.rollerFault != null) {
            o.warnings.add(in.rollerFault + " (release RT / LT, Y / B clears)");
        }
        if (turretTripped) {
            o.warnings.add(turretTripWhy + " (Y clears)");
        }
        if (!scoop.refused().isEmpty()) {
            o.warnings.add(scoop.refused());
        }
        lastDpadDrive = dpad;
        last = copy(in);
        return o;
    }

    /**
     * The OpMode wrote this loop's kicker + indexer commands at {@code tWrite} (read AFTER those writes, BEFORE the
     * blocker): a close's still / limit timers count from the real zero-power write, and the no-ball timer counts
     * forward feeding only from the real forward-power write.
     */
    public void feedWritten(double tWrite) {
        feed.feedWritten(tWrite);
        if (lastFeedIdx <= 0) {
            feedOnSince = Double.NaN;
        } else if (Double.isNaN(feedOnSince)) {
            feedOnSince = tWrite;                           // forward feed power really went on here
        }
    }

    /** the PLAY BLOCK write (review): the indexer / kicker wait CLOSE_S from it, as after any close */
    public void blockerClosedAt(double t) {
        closedT = Math.max(closedT, t);
    }

    /**
     * The OpMode wrote this loop's blocker command at {@code tWrite} (same clock as Inputs.t, read AFTER the servo
     * write): a CLOSE's 0.3 s settle counts from then, so a slow loop (the blocker is written last) cannot shorten it.
     */
    public void blockerWritten(double tWrite) {
        if (closePending) {
            closedT = Math.max(closedT, tWrite);
            closePending = false;
        }
    }

    /** what a clear does to a latched shooter fault ("" = none latched) */
    static String shooterRearmText(TeleOpLogic.Inputs in, boolean byY, boolean spinning, String howToSpin) {
        if (in == null || in.shooterFault == null) {
            return "";
        }
        if (!byY) {
            return " - shooter fault stays (only Y re-arms it)";
        }
        if (in.shooterRearmNo != null) {
            return " - shooter NOT re-armed: " + in.shooterRearmNo;
        }
        return " - shooter re-armed" + (spinning ? ": spins up again" : " (" + howToSpin + ")");
    }

    /**
     * 8 Dec bug bash (BB03 #1): RB STORE on a full stack - the same packed-stack rule as RED / BLUE (DriverMapLogic):
     * stalled (|vel| < packStallTicksPerS) for packStallS after packMinRunS of running = PACKED: power 0, rest
     * packRestS, then try again - before MotorGuard's 0.3 s stall rule can latch an INDEXER JAM.
     */
    private double packRule(double t, double idx, double vel, boolean storing) {
        if (!storing) {
            idxRunSince = Double.NaN;
            idxStallSince = Double.NaN;
            if (!(idx > 0)) {
                packed = false;
            }
            return idx;
        }
        if (packed && t - packedT < cfg.packRestS) {
            idxRunSince = Double.NaN;
            idxStallSince = Double.NaN;
            return 0;                                      // resting on a packed stack
        }
        if (Double.isNaN(idxRunSince)) {
            idxRunSince = t;
        }
        boolean stalled = Double.isFinite(vel) && Math.abs(vel) < cfg.packStallTicksPerS;
        if (!stalled) {
            idxStallSince = Double.NaN;
            if (t - idxRunSince >= cfg.packMinRunS) {
                packed = false;                            // it moves again
            }
        } else if (Double.isNaN(idxStallSince)) {
            idxStallSince = t;
        }
        if (t - idxRunSince >= cfg.packMinRunS && stalled && t - idxStallSince >= cfg.packStallS) {
            packed = true;
            packedT = t;
            idxRunSince = Double.NaN;
            idxStallSince = Double.NaN;
            return 0;
        }
        return idx;
    }

    /** the stack is packed (RB store rests on it) */
    public boolean packed() {
        return packed;
    }

    /** "shooter FAULT: <diagnosis> - fix it, then tap Y" (the full reason is on the !! line) */
    static String shooterFaultText(TeleOpLogic.Inputs in) {
        return "shooter FAULT: " + (in.shooterDiag != null ? in.shooterDiag : "see the !! line")
                + " - fix it, then tap Y (re-arms, no restart)";
    }

    /** B / Y: clear the faults; only Y (allowTurret) clears a turret CURRENT TRIP (re-powers the turret) */
    private String clearFaults(TeleOpLogic.Outputs o, boolean allowTurret) {
        o.clearFaults = true;                              // the OpMode resets indexer / roller guards
        o.rearmShooter = allowTurret;                      // only Y re-arms the shooter (B: flywheel off)
        if (turretTripped && !allowTurret) {
            return "faults cleared (turret trip: tap Y)";
        }
        turretTripped = false;
        return "faults cleared" + shooterRearmText(lastIn, allowTurret, flywheelOn, "X = flywheel ON");
    }

    private void button(String key, String text) {
        btnKey = key;
        btnText = text;
    }

    /** SHOOT ALL ends: the feed closes the blocker next (feed outputs stop first, the blocker after CLOSE_S) */
    private void endVolley(String why) {
        volley = false;
        rbStart = false;
        volleyEnd = why;
        volleyEndPending = true;
    }

    private String rbText(TeleOpLogic.Inputs in, boolean lb, boolean scoopBusy, boolean blockerSettling,
                          boolean flywheelDead, String noShoot, String speed, double idx) {
        if (!in.hasIndexer) {
            return "can't: indexer not configured";
        }
        if (in.indexerFault != null) {
            return "can't: indexer JAM - release RB, tap Y or B";
        }
        if (lb) {
            return "RB + LB: nothing";
        }
        if (volley) {
            String s;
            switch (feed.state()) {
                case BACKOFF:
                case OPEN:
                    s = "SHOOT ALL: blocker opening";
                    break;
                case FEED:
                    s = idx > 0 ? "SHOOT ALL: feeding non-stop (" + shots + " dips seen)" : scoopBusy
                            ? "SHOOT ALL paused: scoop moving" : "SHOOT ALL paused: flywheel " + speed;
                    break;
                case CLOSING:
                    s = "SHOOT ALL: blocker closing";
                    break;
                default:
                    s = "SHOOT ALL waits: " + (scoopBusy ? "scoop moving" : blockerSettling ? "blocker just closed"
                            : flywheelDead ? "flywheel not turning (" + speed + "): shooter not connected?"
                            : "flywheel " + speed);
                    break;
            }
            return s + " | RB again / B = stop";
        }
        if (volleyEnd != null) {
            return "SHOOT ALL ended: " + volleyEnd + (feed.state() != ManualFeed.State.IDLE ? " - blocker closes" : "");
        }
        if (scoopBusy) {
            return "waits: scoop moving";
        }
        if (feed.state() == ManualFeed.State.CLOSING) {
            return feed.heldOpen() ? "waits: GATE HELD OPEN, feed still moving" : "waits: blocker closing";
        }
        if (target > 0 && !rbNoStore && !blockerSettling) {
            return "indexer holds: no store with the flywheel ON - release RB, tap it = SHOOT ALL (B = flywheel OFF)";
        }
        if (in.hasShooter && !rbNoStore && !blockerSettling
                && !(Double.isFinite(in.shooterRpm) && Math.abs(in.shooterRpm) < STORE_MAX_RPM)) {
            return "indexer holds: flywheel still turning (" + speed + ") - stores below "
                    + (int) STORE_MAX_RPM + " RPM";
        }
        return (blockerSettling ? "waits: blocker just closed" : rbNoStore ? "indexer holds: release RB first"
                : packed ? "stack packed (full) - indexer rests, retries" : "indexer IN (store)") + (!flywheelOn ? " - X = flywheel ON, then tap RB = SHOOT ALL"
                : noShoot != null ? " - can't shoot: " + noShoot
                : flywheelDead ? " - can't shoot: flywheel not turning (" + speed + "): shooter not connected?" : "");
    }

    /** what the driver last pressed and what it did / why it could not */
    public String lastButton() {
        return btnKey == null ? "none yet" : btnKey + " -> " + btnText;
    }

    public boolean flywheelOn() {
        return flywheelOn;
    }

    public boolean atSpeed() {
        return atSpeed;
    }

    /** the kicker may run now (flywheel at speed, settled, not recovering from a dip, shooting devices ok) */
    public boolean kickerOn() {
        return lastKicker != 0;                            // 8 Dec bug bash (BB04 #11): the real command
    }

    /** the kicker would run (flywheel at speed, settled, devices ok) - maybe held off (scoop / blocker closing) */
    public boolean kickerReady() {
        return kickOk;
    }

    /** SHOOT ALL (RB tap) is running */
    public boolean volley() {
        return volley;
    }

    /** SHOOT ALL is feeding non-stop (started at speed; dips no longer pause indexer + kicker) */
    public boolean volleyFeeding() {
        return volleyFeeding;
    }

    /** why the last SHOOT ALL ended (null = none since the last RB press) */
    public String volleyEnd() {
        return volleyEnd;
    }

    /** flywheel dips (balls out) counted */
    public int shots() {
        return shots;
    }

    /** STACK EMPTY distance: the whole nip -> kicker path plus one ball pitch, in indexer encoder ticks */
    public double emptyTravelTicks() {
        return (cfg.nipToKickerPitches + 1) * cfg.ballPitchMm * cfg.indexerTicksPerMm;
    }

    public int preset() {
        return preset;
    }

    public double targetRpm() {
        return target;
    }

    public boolean turretTripped() {
        return turretTripped;
    }

    /** an encoder trip happened in this OpMode: the turret angle is not trusted, no jog any more */
    public boolean turretEncoderFault() {
        return turretEncoderDead;
    }

    /** INIT / help screen (short lines) */
    public static String[] gamepadDiagram() {
        return new String[]{
                "Same buttons as RED / BLUE:",
                "LT intake OUT       RT intake IN",
                "LB indexer OUT      RB hold = indexer IN (store, flywheel off)",
                "RB TAP (flywheel ON) = SHOOT ALL until empty; RB again / B = stop",
                "Kicker runs BY ITSELF at speed: a ball on it launches as soon as the flywheel is at speed",
                "L stick drive (HOLD L3 = slow)   R stick turn   D-pad 85 % (R stick turns)",
                "X flywheel ON   B flywheel OFF + clear faults   A scoop OUT / IN   Y clear faults",
                "MANUAL only: R3 = RPM preset NEAR / MID / FAR",
                "MANUAL only: HOLD BACK + D-pad left / right = turret by hand",
                "Always ROBOT-centric: stick up = robot front"
        };
    }

    private static boolean pressed(boolean now, boolean before) {
        return now && !before;
    }

    private static TeleOpLogic.Inputs copy(TeleOpLogic.Inputs in) {
        TeleOpLogic.Inputs c = new TeleOpLogic.Inputs();
        c.a = in.a;
        c.b = in.b;
        c.x = in.x;
        c.y = in.y;
        c.lb = in.lb;
        c.rb = in.rb;
        c.up = in.up;
        c.down = in.down;
        c.left = in.left;
        c.right = in.right;
        c.back = in.back;
        c.start = in.start;
        c.l3 = in.l3;
        c.r3 = in.r3;
        c.lt = in.lt;
        c.rt = in.rt;
        return c;
    }
}
