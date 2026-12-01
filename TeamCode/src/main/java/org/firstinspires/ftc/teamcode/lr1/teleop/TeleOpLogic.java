package org.firstinspires.ftc.teamcode.lr1.teleop;

import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;
import org.firstinspires.ftc.teamcode.lr1.logic.AimGate;
import org.firstinspires.ftc.teamcode.lr1.logic.ShootInterlock;
import org.firstinspires.ftc.teamcode.lr1.logic.ShotTable;
import org.firstinspires.ftc.teamcode.lr1.logic.TurretMath;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Every decision of the LR1 competition TeleOp, as pure Java: {@link Inputs} (gamepad 1 + sensors) in,
 * {@link Outputs} (motor / servo commands + one-shot requests) out, once per loop. The OpMode only copies hardware
 * values in and commands out (kicker + indexer BEFORE the blocker). Unit tested, incl. a simulated match.
 *
 * <pre>
 * Gamepad 1 (one driver)              does
 * left stick                          drive (FIELD-centric; robot-centric when the pose is unhealthy or BACK)
 * right stick X                       turn
 * RB (hold)                           slow drive
 * RT (hold)                           SHOOT: spin up to the table RPM, feed only when ready + aimed; release = stop
 * LT (hold)                           INTAKE (G407: max 4, rollers reverse at 4, pack checks)
 * LB (hold)                           EJECT: rollers out
 * A                                   pre-spin on / off
 * B                                   clear shooter / indexer / rollers / blocker faults (not while shooting);
 *                                     in turret re-zero mode: leave it without zeroing
 * X                                   target CELL: AUDIENCE / REAR (after a TIP)
 * Y Y (double press)                  scoop deploy / stow (deploy only with 0 held)
 * D-pad up / down                     held count +1 / -1 (fix the G407 count)
 * D-pad left / right                  aim trim -1 / +1 deg
 * BACK                                field-centric / robot-centric
 * L3 (hold 0.5 s)                     heading reset: robot FRONT points away from the driver
 * L3 + R3 (hold 0.5 s)                RESET POSE: robot is on the start mark
 * START                               turret re-zero mode (turret limp; D-pad left / right jog it, or turn it
 *                                     by hand), onto the mark, then hold START 1 s = zero there
 * </pre>
 */
public class TeleOpLogic {
    /** one loop of inputs; NaN = not available */
    public static class Inputs {
        public double t;
        // gamepad 1
        public double lx, ly, rx, lt, rt;
        public boolean a, b, x, y, lb, rb, up, down, left, right, back, start, l3, r3;
        // localizer
        public double poseX = Double.NaN, poseY = Double.NaN, heading = Double.NaN, vx = Double.NaN, vy = Double.NaN;
        public boolean poseHealthy;
        // devices present
        public boolean hasTurret, hasShooter, hasIndexer, hasRollers, hasKicker, hasBlocker, hasScoop;
        // turret
        public boolean turretZeroed;
        public double turretDeg = Double.NaN;
        public String turretFault;                  // null = ok
        // shooter
        public double shooterRpm = Double.NaN;
        /** the target the Shooter's ready gate ran on (last loop) */
        public double shooterTargetRpm = 0;
        public boolean shooterReady;
        public String shooterFault;
        // indexer / rollers
        public double idxTicks = Double.NaN, idxVel = Double.NaN, idxAmps = Double.NaN, idxSent;
        public String indexerFault, rollerFault;
        public double rollerAmps = Double.NaN, rollerVel = Double.NaN;
    }

    /** one loop of commands */
    public static class Outputs {
        public final double[] drive = new double[4];  // {FL, FR, BL, BR}
        public double turretPower;
        /** turret re-zero mode: power 0 and FLOAT so it can be turned by hand */
        public boolean turretLimp;
        /** turret re-zero mode: jog power (D-pad left / right) for Turret.driveBench; 0 = none */
        public double turretJog;
        public double shooterRpm;
        public double kicker, indexer, rollers;
        public boolean blockerRetract;
        public ScoopControl.Cmd scoop = ScoopControl.Cmd.NONE;
        public boolean readTurretAmps, readIndexerAmps, readRollerAmps;
        // one-shot requests (true for one loop)
        public boolean zeroTurret, resetPoseToStart, resetHeading, clearFaults;
        public double resetHeadingRad = Double.NaN;
        /** rumble this many ms now (0 = none) */
        public int rumbleMs;
        public boolean fieldCentric;
        public final List<String> warnings = new ArrayList<>();
    }

    public final TeleOpConfig cfg;
    public final FieldConstants.Alliance alliance;
    public final ShotTable table;
    public final ShotSolver solver = new ShotSolver();
    public final ShootControl shoot;
    public final IntakeControl intake;
    public final ScoopControl scoop;
    public final AimGate aimGate = new AimGate();
    private final RateEstimator yaw = new RateEstimator(0.05, true);
    private final Outputs out = new Outputs();
    private Inputs last = new Inputs();

    private FieldConstants.Cell cell = FieldConstants.Cell.AUDIENCE;
    private boolean prespin, forceRobotCentric = false, turretLimp = false, aimed = false, wasInRange = true;
    private boolean wasHealthy = true, headingDone = false, poseDone = false, zeroDone = false;
    private double trimDeg = 0, l3Since = Double.NaN, bothSince = Double.NaN, startSince = Double.NaN;
    private double rumbleAgainT = -1e9, shooterRpmCmd = 0, turretTargetDeg = Double.NaN;
    private String interlock, shotProblem;
    private int loop = 0;

    public TeleOpLogic(FieldConstants.Alliance alliance, TeleOpConfig cfg, ShotTable table) {
        this.alliance = alliance;
        this.cfg = cfg;
        this.table = table;
        this.shoot = new ShootControl(cfg);
        this.intake = new IntakeControl(cfg);
        this.scoop = new ScoopControl(cfg);
        this.prespin = cfg.prespinDefault;
    }

    public Outputs update(Inputs in) {
        Outputs o = out;
        o.warnings.clear();
        o.rumbleMs = 0;
        o.zeroTurret = o.resetPoseToStart = o.resetHeading = o.clearFaults = false;
        o.resetHeadingRad = Double.NaN;
        o.scoop = ScoopControl.Cmd.NONE;
        double t = in.t;
        loop++;

        boolean trigger = in.rt > 0.5 || (shoot.active() && in.rt > 0.3);   // hysteresis: no chatter on a half press
        boolean wantIntake = in.lt > 0.5;

        // ---------- buttons (edges) ----------
        if (pressed(in.a, last.a)) {
            prespin = !prespin;
        }
        if (pressed(in.x, last.x)) {
            cell = cell == FieldConstants.Cell.AUDIENCE ? FieldConstants.Cell.REAR : FieldConstants.Cell.AUDIENCE;
            aimGate.reset();
        }
        if (pressed(in.back, last.back)) {
            forceRobotCentric = !forceRobotCentric;
        }
        if (pressed(in.left, last.left) && !turretLimp) {
            trimDeg = Math.max(-cfg.trimMaxDeg, trimDeg - cfg.trimStepDeg);
        }
        if (pressed(in.right, last.right) && !turretLimp) {
            trimDeg = Math.min(cfg.trimMaxDeg, trimDeg + cfg.trimStepDeg);
        }
        if (pressed(in.up, last.up)) {
            intake.setHeld(intake.g407.held() + 1);
        }
        if (pressed(in.down, last.down)) {
            intake.setHeld(intake.g407.held() - 1);
        }
        handleResets(in, o, t);
        boolean limpBefore = turretLimp;
        handleTurretRezero(in, o, t);
        if (pressed(in.b, last.b) && !limpBefore && !turretLimp && !trigger && !shoot.active()) {
            shoot.resetFault();
            o.clearFaults = true;                          // the OpMode resets shooter / indexer / roller guards
        }

        // ---------- localization ----------
        boolean healthy = in.poseHealthy && ShotSolver.finite(in.poseX, in.poseY, in.heading);
        double vx = Double.isFinite(in.vx) ? in.vx : Double.NaN, vy = Double.isFinite(in.vy) ? in.vy : Double.NaN;
        double yawRate = healthy ? yaw.update(t, in.heading) : 0;
        if (!healthy) {
            yaw.reset();
        }
        if (wasHealthy && !healthy) {
            o.rumbleMs = Math.max(o.rumbleMs, 500);
        }
        wasHealthy = healthy;
        if (healthy) {
            solver.solve(in.poseX, in.poseY, in.heading, vx, vy, yawRate, FieldConstants.cell(alliance, cell), table,
                    cfg, trimDeg);
        } else {
            solver.solve(Double.NaN, Double.NaN, Double.NaN, 0, 0, 0, null, table, cfg, trimDeg);
        }
        boolean manual = !healthy && cfg.manualFallbackEnabled;

        // ---------- drive ----------
        o.fieldCentric = healthy && !forceRobotCentric;
        double[] d = DriveMath.drive(in.lx, in.ly, in.rx, o.fieldCentric, in.heading,
                FieldConstants.driverForwardRad(alliance), in.rb, cfg);
        System.arraycopy(d, 0, o.drive, 0, 4);

        // ---------- interlocks ----------
        interlock = ShootInterlock.reason(in.hasBlocker, in.hasKicker, in.hasIndexer, in.hasShooter, in.hasTurret,
                in.turretZeroed, in.turretFault, in.shooterFault, in.indexerFault);
        if (interlock == null && turretLimp) {
            interlock = "NO SHOOTING: turret re-zero mode (START)";
        }
        if (interlock == null && !healthy && !manual) {
            interlock = "NO SHOOTING: localization unhealthy";
        }
        boolean interlockOk = interlock == null;

        // ---------- turret aim ----------
        boolean turretOk = in.turretZeroed && Double.isFinite(in.turretDeg) && in.turretFault == null && !turretLimp;
        boolean inLoadRange = turretOk && TurretMath.inLoadRange(in.turretDeg);
        boolean loadWanted = !shoot.active() && !trigger && intake.wantsLoadRange(wantIntake);
        double wantedDeg;      // unwrapped wish (for the aim gate: a CELL in the dead zone is never aimed)
        double ff = 0;
        if (healthy) {
            wantedDeg = solver.turretWantedDeg;
            turretTargetDeg = solver.turretLegalDeg;
            if (solver.turretInRange) {
                ff = cfg.turretKv * solver.turretRateDegS;
            } else if (Double.isFinite(in.turretDeg)) {
                // target in the dead zone around forward: wait at the soft limit on the turret's own side (a wish
                // near 0 / 360 must not flip the target between 10 and 350 from loop to loop)
                turretTargetDeg = in.turretDeg <= TurretMath.MARK_DEG ? TurretMath.MIN_DEG : TurretMath.MAX_DEG;
            }
        } else if (manual) {
            wantedDeg = TurretMath.MARK_DEG;
            turretTargetDeg = TurretMath.MARK_DEG;
        } else {
            wantedDeg = Double.NaN;
            turretTargetDeg = Double.NaN;
        }
        if (loadWanted && Double.isFinite(turretTargetDeg)) {
            double lo = LR1Config.TURRET_LOAD_MIN_DEG + cfg.loadRangeMarginDeg;
            double hi = LR1Config.TURRET_LOAD_MAX_DEG - cfg.loadRangeMarginDeg;
            double c = Math.max(lo, Math.min(hi, turretTargetDeg));
            if (c != turretTargetDeg) {
                turretTargetDeg = c;
                ff = 0;
            }
        }
        o.turretLimp = turretLimp;
        // re-zero mode: D-pad left / right jog it onto the mark (nobody may touch the robot in a match)
        o.turretJog = !turretLimp ? 0 : in.left == in.right ? 0 : in.left ? -cfg.turretJogPower : cfg.turretJogPower;
        if (!turretOk || !Double.isFinite(turretTargetDeg)) {
            o.turretPower = 0;
        } else {
            o.turretPower = TurretMath.seekPower(in.turretDeg, turretTargetDeg, cfg.turretKp) + ff;
        }
        if (!Double.isFinite(o.turretPower)) {
            o.turretPower = 0;
        }
        aimed = turretOk && Double.isFinite(wantedDeg)
                && aimGate.update(t, in.turretDeg, in.turretDeg + TurretMath.wrap180(wantedDeg - in.turretDeg));
        if (!turretOk || !Double.isFinite(wantedDeg)) {
            aimGate.reset();
        }
        boolean inRange = !healthy || solver.turretInRange;
        if (wasInRange && !inRange) {
            o.rumbleMs = Math.max(o.rumbleMs, 300);
        }
        if (!inRange && trigger && t >= rumbleAgainT) {
            o.rumbleMs = Math.max(o.rumbleMs, 200);
            rumbleAgainT = t + 1.0;
        }
        wasInRange = inRange;

        // ---------- shot gates ----------
        boolean geometryOk = healthy ? solver.geometryOk() : manual;
        shotProblem = !healthy ? (manual ? "MANUAL AIM: pose lost - turret straight back, aim with the robot" : "NO POSE")
                : solver.geometryProblem();
        boolean aimOk = aimed && geometryOk;

        // ---------- flywheel ----------
        double wantRpm = healthy ? solver.rpm : manual ? cfg.manualRpm : 0;
        if (!Double.isFinite(wantRpm) || wantRpm < 0) {
            wantRpm = 0;
        }
        boolean spin = (trigger || shoot.active() || prespin) && in.shooterFault == null && in.hasShooter;
        double target = spin ? wantRpm : 0;
        // hysteresis: a new target resets the ready gate, so small distance changes must not move it
        if (target == 0 || shooterRpmCmd == 0 || Math.abs(target - shooterRpmCmd) >= cfg.rpmUpdateStep) {
            shooterRpmCmd = Math.min(LR1Config.SHOOTER_MAX_RPM, target);
        }
        o.shooterRpm = shooterRpmCmd;

        // ---------- shoot sequence (owns kicker, blocker and - while active - the indexer) ----------
        // readiness only counts for the target commanded NOW (Shooter's gate ran on last loop's target), finite RPM
        boolean readyNow = in.shooterReady && in.shooterFault == null && Double.isFinite(in.shooterRpm)
                && shooterRpmCmd > 0 && Math.abs(in.shooterTargetRpm - shooterRpmCmd) < 0.5;
        shoot.update(t, trigger, interlockOk, readyNow, aimOk, in.shooterRpm, shooterRpmCmd, in.idxTicks,
                in.idxVel, inLoadRange, intake.g407);
        if (shoot.takeFaultEvent()) {
            o.rumbleMs = Math.max(o.rumbleMs, 800);
        }

        // ---------- intake (G407 owner; owns the indexer while not shooting) ----------
        boolean indexerFree = !shoot.active() && !trigger && in.indexerFault == null && in.hasIndexer;
        boolean rollersOk = in.hasRollers && in.rollerFault == null;
        intake.update(t, wantIntake && rollersOk, in.lb && rollersOk, indexerFree, inLoadRange, in.idxTicks,
                in.idxVel, in.idxAmps, in.idxSent, in.rollerAmps, in.rollerVel);
        if (intake.g407.takeFullEvent()) {
            o.rumbleMs = Math.max(o.rumbleMs, 400);
        }
        if (intake.g407.takeDisagreeEvent()) {
            o.rumbleMs = Math.max(o.rumbleMs, 250);
        }

        o.kicker = shoot.kickerPower();
        o.indexer = shoot.active() ? shoot.indexerPower() : intake.indexerPower();
        o.rollers = rollersOk ? intake.rollerPower() : 0;
        o.blockerRetract = shoot.retract();

        // ---------- scoop ----------
        if (in.hasScoop) {
            o.scoop = scoop.update(t, pressed(in.y, last.y), intake.g407.held(), shoot.active());
        }

        // ---------- current reads for the next loop (each one is a hub command) ----------
        boolean slowZone = Double.isFinite(in.turretDeg) && TurretMath.inSlowZone(in.turretDeg);
        o.readTurretAmps = slowZone || loop % Math.max(1, cfg.turretAmpsEvery) == 0;
        o.readIndexerAmps = intake.wantsIndexerAmps() || o.indexer != 0;
        o.readRollerAmps = intake.wantsRollerAmps() || o.rollers != 0;

        warnings(in, o, healthy);
        copy(in);
        return o;
    }

    private void handleResets(Inputs in, Outputs o, double t) {
        boolean both = in.l3 && in.r3;
        if (both) {
            if (Double.isNaN(bothSince)) {
                bothSince = t;
            }
            l3Since = Double.NaN;                           // the chord is not a heading reset
            headingDone = true;
            if (!poseDone && t - bothSince >= cfg.holdResetS) {
                poseDone = true;
                o.resetPoseToStart = true;
                yaw.reset();
                aimGate.reset();
                o.rumbleMs = Math.max(o.rumbleMs, 300);
            }
        } else {
            bothSince = Double.NaN;
            poseDone = false;
        }
        if (in.l3 && !in.r3) {
            if (Double.isNaN(l3Since)) {
                l3Since = t;
            }
            if (!headingDone && t - l3Since >= cfg.holdResetS) {
                headingDone = true;
                o.resetHeading = true;
                o.resetHeadingRad = FieldConstants.driverForwardRad(alliance);
                yaw.reset();
                aimGate.reset();
                o.rumbleMs = Math.max(o.rumbleMs, 200);
            }
        }
        if (!in.l3) {
            l3Since = Double.NaN;
            headingDone = false;
        }
    }

    /** START = limp (turn by hand onto the mark); hold START 1 s while limp = zero; B = leave without zeroing */
    private void handleTurretRezero(Inputs in, Outputs o, double t) {
        if (!in.hasTurret) {
            return;
        }
        if (!turretLimp) {
            if (pressed(in.start, last.start) && !shoot.active()) {
                turretLimp = true;
                zeroDone = true;                            // this press does not count toward the 1 s hold
                startSince = Double.NaN;
                aimGate.reset();
            }
            return;
        }
        if (pressed(in.b, last.b) && !in.start) {
            turretLimp = false;                            // keep the old zero
            return;
        }
        if (!in.start) {
            zeroDone = false;
            startSince = Double.NaN;
            return;
        }
        if (Double.isNaN(startSince)) {
            startSince = t;
        }
        if (!zeroDone && t - startSince >= 1.0) {
            zeroDone = true;
            o.zeroTurret = true;
            turretLimp = false;
            aimGate.reset();
            o.rumbleMs = Math.max(o.rumbleMs, 400);
        }
    }

    private void warnings(Inputs in, Outputs o, boolean healthy) {
        List<String> w = o.warnings;
        if (!healthy) {
            w.add(cfg.manualFallbackEnabled
                    ? "POSE UNHEALTHY: robot-centric, MANUAL AIM (turret straight back)"
                    : "POSE UNHEALTHY: robot-centric, no shooting");
        }
        if (turretLimp) {
            w.add("TURRET RE-ZERO: D-pad left / right jog it onto the mark (or by hand), then HOLD START 1 s (B = cancel)");
        } else if (in.hasTurret && !in.turretZeroed) {
            w.add("TURRET NOT ZEROED: it does not move - START, turn onto the mark, hold START");
        }
        if (healthy && !solver.turretInRange) {
            w.add(String.format(Locale.US, "TARGET OUT OF TURRET RANGE: wants %.0f deg (10..350) - turn the robot",
                    solver.turretWantedDeg));
        }
        if (interlock != null) {
            w.add(interlock);
        }
        if (in.turretFault != null) {
            w.add(in.turretFault);
        }
        if (in.shooterFault != null) {
            w.add(in.shooterFault + " (B clears)");
        }
        if (in.indexerFault != null) {
            w.add(in.indexerFault + " (B clears)");
        }
        if (in.rollerFault != null) {
            w.add(in.rollerFault + " (B clears)");
        }
        if (!shoot.seq.fault().isEmpty()) {
            w.add("BLOCKER: " + shoot.seq.fault() + " (B clears)");
        }
        if (!scoop.refused().isEmpty()) {
            w.add(scoop.refused());
        }
        if (intake.g407.packCheckWanted() && intake.run() != IntakeControl.Run.RUNNING) {
            w.add("G407: " + intake.status());
        }
        if (forceRobotCentric) {
            w.add("ROBOT-CENTRIC (BACK)");
        }
        if (in.rt > 0.5 && !shoot.active() && intake.g407.held() == 0) {
            w.add("0 BALLS COUNTED: nothing to shoot (D-pad up if the count is wrong)");
        }
    }

    /** telemetry lines (the OpMode prints them every few loops) */
    public List<String> describe(Inputs in) {
        List<String> l = new ArrayList<>();
        l.add(String.format(Locale.US, "Pose %.1f, %.1f in  %.1f deg  %s  v %.0f in/s  yaw %.0f deg/s",
                in.poseX, in.poseY, Math.toDegrees(in.heading), in.poseHealthy ? "OK" : "UNHEALTHY",
                solver.speedInPerS, solver.yawRateDegS));
        l.add(String.format(Locale.US, "Target %s CELL  dist %.1f in (virtual %.1f, tof %.2f s)  off-axis %.0f deg",
                cell, solver.realDistanceIn, solver.distanceIn, solver.tofS, solver.offAxisDeg));
        l.add(String.format(Locale.US, "Shooter %.0f / %.0f RPM  ready %s  prespin %s", in.shooterRpm, shooterRpmCmd,
                in.shooterReady, prespin ? "ON" : "off"));
        l.add(String.format(Locale.US, "Turret %.1f -> %.1f deg (wants %.1f)  trim %+.0f  aimed %s", in.turretDeg,
                turretTargetDeg, solver.turretWantedDeg, trimDeg, aimed));
        l.add(String.format(Locale.US, "Balls held %d  (pack %d, in %d edges, out %d)  %s", intake.g407.held(),
                intake.lastReading(), intake.g407.edges(), intake.g407.shots(), intake.status()));
        l.add("Shoot " + shoot.status() + "  ready " + in.shooterReady + "  aim " + aimed
                + (shotProblem == null ? "" : "  gate: " + shotProblem));
        l.add("Scoop " + scoop.state() + "   drive " + (out.fieldCentric ? "FIELD" : "ROBOT") + "-centric");
        return l;
    }

    private static boolean pressed(boolean now, boolean before) {
        return now && !before;
    }

    private void copy(Inputs in) {
        Inputs c = new Inputs();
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
        last = c;
    }

    // ---- read-outs for telemetry / tests ----
    public FieldConstants.Cell cell() {
        return cell;
    }

    public boolean prespin() {
        return prespin;
    }

    public double trimDeg() {
        return trimDeg;
    }

    public boolean aimed() {
        return aimed;
    }

    public boolean turretLimp() {
        return turretLimp;
    }

    public String interlock() {
        return interlock;
    }

    public String shotProblem() {
        return shotProblem;
    }

    public double turretTargetDeg() {
        return turretTargetDeg;
    }

    public int held() {
        return intake.g407.held();
    }

    /** gamepad layout for the INIT screen */
    public static String[] gamepadDiagram() {
        return new String[]{
                "      LT intake          RT SHOOT (hold)",
                "      LB eject           RB slow",
                "   BACK field/robot   START turret re-zero",
                "  [L stick] drive        (Y) YY scoop",
                "   L3 hold: heading    (X) CELL  (B) clear faults",
                "   L3+R3: POSE RESET      (A) pre-spin",
                "  D-pad up/dn held +/-1   left/right aim trim (re-zero: jog)",
                "               [R stick X] turn"
        };
    }
}
