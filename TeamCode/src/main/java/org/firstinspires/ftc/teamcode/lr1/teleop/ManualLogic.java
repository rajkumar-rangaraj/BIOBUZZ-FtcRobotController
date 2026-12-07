package org.firstinspires.ftc.teamcode.lr1.teleop;

import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;
import org.firstinspires.ftc.teamcode.lr1.logic.ManualFeed;

import java.util.Locale;

/**
 * The brain of "LR1 TeleOp MANUAL (backup)", pure Java (unit tested): everything by hand, no pose, no auto-aim. 6 Dec:
 * the COMMON button map - the same button does the same job as in LR1 TeleOp RED / BLUE ({@link DriverMapLogic})
 * wherever MANUAL has that job:
 * <pre>
 * left stick / right stick X    drive (always ROBOT-centric: stick up = robot front) / turn; HOLD L3 = slow
 * D-pad (hold)                  FULL speed; release = stop (sticks drive again from neutral)
 * RT / LT (hold)                intake IN / OUT
 * RB (hold)                     indexer IN (store) - and SHOOT once the flywheel is ON and at speed (back-off, blocker
 *                               opens, indexer + kicker feed while at speed; release = stop, blocker closes)
 * LB (hold)                     indexer OUT
 * X                             flywheel ON at the selected preset (the turret stays where it is)
 * B                             flywheel OFF + turret stop + clear faults
 * A                             scoop OUT / IN (one press; the first press = OUT)
 * Y                             clear faults
 * MANUAL only:  R3              RPM preset NEAR -> MID -> FAR -> NEAR
 *               HOLD BACK + D-pad left / right   turret by hand (+-{@value #TURRET_RANGE_DEG} deg from INIT)
 * START                         nothing in MANUAL (RED / BLUE: switch the target CELL)
 * </pre>
 * Inputs: {@link TeleOpLogic.Inputs} with {@code turretDeg} = the turret angle FROM INIT (NaN = no turret).
 */
public class ManualLogic {
    public static final double[] RPM_PRESETS = {2600, 2750, 2880};
    public static final String[] PRESET_NAMES = {"NEAR", "MID", "FAR"};
    public static final double COLLECT_POWER = 0.8, EJECT_POWER = 0.6, PACK_POWER = 0.4, UNJAM_POWER = 0.4;
    public static final double TURRET_POWER = 0.25, TURRET_RANGE_DEG = 120.0, TURRET_TRIP_S = 0.25;
    public static final double FLYWHEEL_OK_FRACTION = 0.95;
    /** the flywheel counts as "not turning" (shooter not connected?) after this long below 10 % of its target */
    public static final double FLYWHEEL_DEAD_S = 2.0;

    public final TeleOpConfig cfg;
    public final ManualFeed feed = new ManualFeed();
    public final ScoopControl scoop;
    private final TeleOpLogic.Outputs out = new TeleOpLogic.Outputs();
    private TeleOpLogic.Inputs last = null;
    private boolean flywheelOn = false, turretTripped = false, dpadLatch = false, atSpeed = false;
    private boolean dpadForTurret = false, lastDpadDrive = false, lastRetract = false;
    private double closedT = -1e9;
    private boolean closePending = false;
    private int preset = 0;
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
        if (!anyDpad) {
            dpadForTurret = false;
        } else if (turretChord) {
            dpadForTurret = true;
        }
        boolean dpad = live && !turretChord && !dpadForTurret && anyDpad;
        boolean shooterOk = in.hasShooter && in.shooterFault == null;
        boolean canShoot = shooterOk && in.hasKicker && in.hasBlocker && in.hasIndexer && in.indexerFault == null;

        // ---------- taps ----------
        if (live && pressed(in.x, last.x)) {
            flywheelOn = true;
            o.rumbleMs = 150;
            button("X", "flywheel ON");                    // the reason it cannot spin is added below
        }
        if (live && pressed(in.b, last.b)) {
            flywheelOn = false;
            o.rumbleMs = 150;
            button("B", "flywheel OFF, turret stop, " + clearFaults(o, false));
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
            button("D-pad", "FULL speed drive (release = stop)");
        }

        // ---------- drive (robot-centric) ----------
        boolean sticksNeutral = DriveMath.deadband(in.lx, cfg.stickDeadband) == 0
                && DriveMath.deadband(in.ly, cfg.stickDeadband) == 0
                && DriveMath.deadband(in.rx, cfg.stickDeadband) == 0;
        if (dpad) {
            dpadLatch = true;
            double[] p = DriveMath.dpadFull(in.up, in.down, in.left, in.right, false, Double.NaN, Double.NaN);
            System.arraycopy(p, 0, o.drive, 0, 4);
        } else {
            if (dpadLatch && sticksNeutral) {
                dpadLatch = false;
            }
            if (dpadLatch) {
                java.util.Arrays.fill(o.drive, 0);
            } else {
                double[] d = DriveMath.drive(in.lx, in.ly, in.rx, false, Double.NaN, 0, live && in.l3, cfg);
                System.arraycopy(d, 0, o.drive, 0, 4);
            }
        }

        // ---------- flywheel ----------
        target = flywheelOn && shooterOk ? RPM_PRESETS[preset] : 0;
        o.shooterRpm = target;
        atSpeed = target > 0 && in.shooterRpm >= FLYWHEEL_OK_FRACTION * target;
        if (target > 0 && !(in.shooterRpm >= 0.1 * target)) {
            if (Double.isNaN(flyLowSince)) {
                flyLowSince = t;
            }
        } else {
            flyLowSince = Double.NaN;
        }
        boolean flywheelDead = !Double.isNaN(flyLowSince) && t - flyLowSince >= FLYWHEEL_DEAD_S;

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
        // RB: SHOOT once the flywheel is ON and at speed (then it keeps going, pausing while the speed is low); before
        // that, and with no shooter / kicker / blocker, RB stores (indexer IN, blocker closed)
        // (a new shoot sequence never starts while the scoop swings; the scoop itself refuses while the feed runs)
        // ... nor while the blocker is still getting down after a close (no reopen within CLOSE_S of the close command)
        boolean settlingBefore = t - closedT < ManualFeed.CLOSE_S;
        boolean shootHeld = rb && !lb && flywheelOn && canShoot
                && (feed.state() != ManualFeed.State.IDLE || (atSpeed && !scoopBusy && !settlingBefore));
        feed.update(t, shootHeld, atSpeed);
        // the blocker was just commanded closed: no indexer either way until it has had CLOSE_S to get down
        if (lastRetract && !feed.blockerRetract) {
            closedT = t;                                    // provisional: blockerWritten() moves it to the real write
            closePending = true;
        }
        lastRetract = feed.blockerRetract;
        boolean blockerSettling = t - closedT < ManualFeed.CLOSE_S;
        double idx = feed.indexer;
        if (feed.state() == ManualFeed.State.IDLE) {
            idx = blockerSettling ? 0 : rb && !lb ? PACK_POWER : lb && !rb ? -UNJAM_POWER : 0;
        }
        boolean idxOk = in.hasIndexer && in.indexerFault == null;
        if (!idxOk || scoopBusy) {
            idx = 0;
        }
        o.indexer = idx;
        o.readIndexerAmps = idx != 0;
        o.kicker = in.hasKicker && !scoopBusy ? feed.kicker : 0;
        o.blockerRetract = feed.blockerRetract;

        // ---------- collector ----------
        boolean rollersOk = in.hasRollers && in.rollerFault == null && !scoopBusy;
        o.rollers = !rollersOk || (rt && lt) ? 0 : rt ? COLLECT_POWER : lt ? -EJECT_POWER : 0;
        o.readRollerAmps = o.rollers != 0;

        // ---------- turret by hand: HOLD BACK + D-pad right / left, +-120 deg from INIT, current cut-off ----------
        double rel = in.turretDeg;
        double tp = turretChord && in.right && !in.left ? TURRET_POWER : turretChord && in.left && !in.right
                ? -TURRET_POWER : 0;
        boolean turretAsked = tp != 0;
        if (Double.isFinite(rel) && ((rel >= TURRET_RANGE_DEG && tp > 0) || (rel <= -TURRET_RANGE_DEG && tp < 0))) {
            tp = 0;
        }
        if (Double.isFinite(turretAmps) && turretAmps > LR1Config.TURRET_LIMIT_AMPS) {
            if (Double.isNaN(turretHighSince)) {
                turretHighSince = t;
            } else if (t - turretHighSince >= TURRET_TRIP_S) {
                turretTripped = true;
            }
        } else {
            turretHighSince = Double.NaN;
        }
        if (turretTripped || in.b || !in.hasTurret) {
            tp = 0;
        }
        o.turretPower = tp;
        o.readTurretAmps = tp != 0;
        if (turretAsked) {
            button("BACK + D-pad", !in.hasTurret ? "can't: turret not configured" : turretTripped
                    ? "can't: turret CURRENT TRIP - tap Y" : tp == 0 ? String.format(Locale.US,
                    "can't: turret at the +-%.0f deg limit (cable loop)", TURRET_RANGE_DEG)
                    : String.format(Locale.US, "turret %s, %+.0f deg from INIT", tp > 0 ? "RIGHT" : "LEFT", rel));
        }

        // ---------- "Last button": refreshed while it matters ----------
        String noShoot = !in.hasShooter ? "shooter not configured" : in.shooterFault != null
                ? "shooter FAULT (see the !! line; not connected?) - Y / B clears" : !in.hasKicker ? "kicker not configured" : !in.hasBlocker
                ? "blocker not configured" : !in.hasIndexer ? "indexer not configured" : in.indexerFault != null
                ? "indexer JAM (Y / B clears)" : null;
        String speed = String.format(Locale.US, "%.0f / %.0f RPM", in.shooterRpm, target);
        if ("X".equals(btnKey) && flywheelOn) {
            btnText = "flywheel ON " + PRESET_NAMES[preset] + (!shooterOk ? " - can't spin: " + noShoot
                    : flywheelDead ? " - not turning (" + speed + "): shooter not connected?"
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
        if (rb && ("RB".equals(btnKey) || !last.rb)) {
            String s;
            if (!in.hasIndexer) {
                s = "can't: indexer not configured";
            } else if (in.indexerFault != null) {
                s = "can't: indexer JAM - release RB, tap Y or B";
            } else if (scoopBusy) {
                s = "waits: scoop moving";
            } else if (lb) {
                s = "RB + LB: nothing";
            } else {
                switch (feed.state()) {
                    case BACKOFF:
                    case OPEN:
                        s = "SHOOT: blocker opening";
                        break;
                    case FEED:
                        s = atSpeed ? "SHOOT: feeding" : "SHOOT paused: flywheel " + speed;
                        break;
                    case CLOSING:
                        s = "waits: blocker closing";
                        break;
                    default:
                        s = (blockerSettling ? "waits: blocker just closed" : "indexer IN (store)")
                                + (!flywheelOn ? " - X = flywheel ON to shoot"
                                : noShoot != null ? " - can't shoot: " + noShoot
                                : flywheelDead ? " - can't shoot: flywheel not turning (" + speed
                                + "): shooter not connected?" : " - shoots at speed (" + speed + ")");
                }
            }
            button("RB", s);
        }

        // ---------- warnings ----------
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
            o.warnings.add("TURRET CURRENT TRIP (Y clears)");
        }
        if (!scoop.refused().isEmpty()) {
            o.warnings.add(scoop.refused());
        }
        lastDpadDrive = dpad;
        last = copy(in);
        return o;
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

    /** B / Y: clear the faults; only Y (allowTurret) clears a turret CURRENT TRIP (re-powers the turret) */
    private String clearFaults(TeleOpLogic.Outputs o, boolean allowTurret) {
        o.clearFaults = true;                              // the OpMode resets shooter / indexer / roller guards
        if (turretTripped && !allowTurret) {
            return "faults cleared (turret trip: tap Y)";
        }
        turretTripped = false;
        return "faults cleared";
    }

    private void button(String key, String text) {
        btnKey = key;
        btnText = text;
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

    public int preset() {
        return preset;
    }

    public double targetRpm() {
        return target;
    }

    public boolean turretTripped() {
        return turretTripped;
    }

    /** INIT / help screen (short lines) */
    public static String[] gamepadDiagram() {
        return new String[]{
                "Same buttons as RED / BLUE:",
                "LT intake OUT       RT intake IN",
                "LB indexer OUT      RB indexer IN / SHOOT (flywheel at speed)",
                "L stick drive (HOLD L3 = slow)   R stick turn   D-pad FULL speed",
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
