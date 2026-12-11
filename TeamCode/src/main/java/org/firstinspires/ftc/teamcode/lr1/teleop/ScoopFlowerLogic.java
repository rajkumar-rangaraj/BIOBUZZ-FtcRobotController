package org.firstinspires.ftc.teamcode.lr1.teleop;

import org.firstinspires.ftc.teamcode.auto.AutoField;
import org.firstinspires.ftc.teamcode.lr1.auto.FlowerCollect;

/**
 * Brain of the TeleOp "LR1 Scoop Flower" (pure Java, unit tested). One driver, gamepad 1 or 2 ({@link DriverPad}).
 * <pre>
 * left stick / right stick X   drive ROBOT-centric / turn (MANUAL's mapping); HOLD L3 = slow
 * D-pad (hold)                 85 % drive + right stick X turn (MANUAL's DpadDrive)
 * A                            AUTO COLLECT here: robot square to the FLOWER, intake bumper ~6 in from its ring -
 *                              scoop DOWN, collector + indexer ON, creep in, wiggle 3x, back off, scoop UP (needs the
 *                              Pinpoint; the robot drives itself - any stick / D-pad = stop, the driver drives)
 * X                            MANUAL COLLECT: scoop DOWN + collector + indexer ON, YOU drive (no wheel above
 *                              slowScale while the scoop is down, any input); X again = stop
 * B                            stop: collector + indexer OFF. Near the FLOWER the scoop stays DOWN limp (review 1:
 *                              never swung up into the ring) and lifts once backed 3 in and still; B / X again = lift now
 * Y                            clear a collector / indexer JAM
 * </pre>
 * Never shoots: flywheel 0, kicker 0, gate LOCKED ({@link FlowerCollect.Out}). The robot is held still while the scoop
 * swings (~0.6 s). Review 2: at PLAY the scoop state is UNKNOWN (a STOP at a FLOWER may have left it down there):
 * nothing is commanded, the drive is capped at slowScale and A / X are refused until the driver has driven clear and
 * pressed B (= lift, robot held still for the swing).
 */
public class ScoopFlowerLogic {
    /** sticks idle this long (no pose) = still enough to swing the scoop */
    public static final double IDLE_STILL_S = 0.3;

    public static final class Out {
        public final double[] drive = new double[4];
        public double rollers, indexer;
        public ScoopControl.Cmd scoop = ScoopControl.Cmd.NONE;
        public boolean clearJams;
        public int rumbleMs;
        public final double kicker = 0, shooterRpm = 0;
        public final boolean gateLocked = true;
    }

    public final TeleOpConfig cfg;
    public final FlowerCollect collect;
    private final DpadDrive dpadDrive = new DpadDrive();
    private final FlowerCollect.Motion motion = new FlowerCollect.Motion();
    private final FlowerCollect.Inputs cin = new FlowerCollect.Inputs();
    private final Out out = new Out();
    private boolean first = true, lastA, lastB, lastX, lastY;
    private double zeroSince = Double.NaN, liftT = Double.NaN, liftReqT = Double.NaN;
    /** review 2: at PLAY the scoop may be anywhere (e.g. down at a FLOWER after a STOP): unknown until B lifts it */
    private boolean scoopUnknown = true;
    private String lastButton = "-";

    public ScoopFlowerLogic(TeleOpConfig cfg) {
        this.cfg = cfg;
        collect = new FlowerCollect(cfg);
    }

    /**
     * @param in        the pad (DriverPad.read) and in.t
     * @param pose      the Pinpoint pose in its own frame (null = none / unhealthy)
     * @param balls     balls held (-1 = unknown)
     */
    public Out update(TeleOpLogic.Inputs in, AutoField.Pose pose, boolean rollerJam, boolean indexerJam,
                      double idxVel, boolean hasScoop, int balls) {
        Out o = out;
        double t = in.t;
        o.scoop = ScoopControl.Cmd.NONE;
        o.clearJams = false;
        o.rumbleMs = 0;
        if (first) {                                        // a button held from INIT is no press
            // review 2: NO scoop command at PLAY - a STOP at the FLOWER may have left it down AT the ring (the hub's
            // STOP failsafe left it limp). State unknown until the driver has driven clear and pressed B.
            lastA = in.a;
            lastB = in.b;
            lastX = in.x;
            lastY = in.y;
            first = false;
        }
        boolean live = !in.start;                           // START + A / B = Driver Station chords
        boolean aP = live && in.a && !lastA, bP = live && in.b && !lastB, xP = live && in.x && !lastX;
        boolean yP = live && in.y && !lastY;
        lastA = in.a;
        lastB = in.b;
        lastX = in.x;
        lastY = in.y;
        boolean anyDpad = in.up || in.down || in.left || in.right;
        boolean sticks = DriveMath.deadband(in.lx, cfg.stickDeadband) != 0
                || DriveMath.deadband(in.ly, cfg.stickDeadband) != 0 || DriveMath.deadband(in.rx, cfg.stickDeadband) != 0;
        motion.update(t, pose);
        // review 3: "still" = the wheels were commanded 0 from an EARLIER loop on (not this one) AND measured still
        // (with a pose), or 0 for IDLE_STILL_S (no pose) - whatever the sticks do
        boolean stillZero = !Double.isNaN(zeroSince) && t > zeroSince
                && (pose != null ? motion.still() : t - zeroSince >= IDLE_STILL_S);

        boolean stowing = t - liftT < FlowerCollect.STOW_WAIT_S;
        if (scoopUnknown && !stowing && !Double.isNaN(liftT)) {
            scoopUnknown = false;                            // B lifted it: known UP now
        }
        // review 2: ONE button action per loop (B > X > A > Y); B / X lift a limp scoop only if it was already
        // waiting BEFORE this loop
        boolean wasClearWait = collect.clearWait();
        if (bP && scoopUnknown) {
            dpadDrive.stop();
            if (!stowing && Double.isNaN(liftReqT)) {
                liftReqT = t;                                // review 3: wheels 0 and still FIRST, then the servo
                lastButton = "B -> stopping the robot, then scoop UP";
            }
            o.rumbleMs = 150;
        } else if (bP) {
            dpadDrive.stop();
            if (wasClearWait) {
                collect.forceStow(t, false);                 // review 2: B = collector + indexer OFF, then the lift
                lastButton = "B -> collector + indexer OFF, scoop UP now (you said it is clear)";
            } else if (collect.active()) {
                collect.cancel(t, "B");
                lastButton = collect.clearWait() ? "B -> stop: SCOOP LEFT DOWN (limp) near the FLOWER - back away "
                        + "and stop (it lifts by itself) or B again = lift now" : "B -> cancel: scoop UP, all off";
            } else {
                collect.cancel(t, "B");                      // 11 Dec: also ends a running collector tail
                lastButton = "B -> collector + indexer OFF";
            }
            o.rumbleMs = 150;
        } else if (xP) {
            if (scoopUnknown) {
                lastButton = "X -> can't yet: scoop state unknown - drive clear, then press B to lift";
            } else if (wasClearWait) {
                collect.forceStow(t);
                lastButton = "X -> scoop UP now (you said it is clear)";
            } else if (collect.active() && !collect.drives()) {
                collect.cancel(t, "X", true);                // 11 Dec: a normal stop - feed on through the lift + tail
                lastButton = collect.clearWait() ? "X -> stop: SCOOP LEFT DOWN (limp) - back away and stop (it lifts "
                        + "by itself) or X / B again = lift now" : "X -> stop: scoop UP, all off";
            } else if (collect.active()) {
                lastButton = "X -> busy (" + collect.state() + ") - B cancels";
            } else if (!hasScoop) {
                lastButton = "X -> can't: scoop not configured";
            } else {
                collect.startManual(t);
                lastButton = "X -> MANUAL COLLECT: scoop DOWN, drive in slowly (X / B = stop)";
                o.rumbleMs = 150;
            }
        } else if (aP) {
            if (scoopUnknown) {
                lastButton = "A -> can't yet: scoop state unknown - drive clear, then press B to lift";
            } else if (collect.active()) {
                lastButton = "A -> busy (" + collect.state() + ") - B cancels";
            } else if (!hasScoop) {
                lastButton = "A -> can't: scoop not configured";
            } else if (pose == null) {
                lastButton = "A -> can't: no Pinpoint pose - use X (manual collect)";
            } else {
                collect.startAuto(t);
                lastButton = "A -> AUTO COLLECT: hands off the sticks (any stick = cancel)";
                o.rumbleMs = 150;
            }
        } else if (yP) {
            o.clearJams = true;
            lastButton = "Y -> clear collector / indexer JAM";
        }
        if (collect.active() && collect.drives() && (sticks || anyDpad)
                && collect.state() != FlowerCollect.State.STOW) {
            collect.cancel(t, "driver took over (stick / D-pad)");
            lastButton = collect.clearWait() ? "sticks -> AUTO COLLECT stopped, YOU drive: SCOOP DOWN (limp) - back "
                    + "away and stop, it lifts by itself (B = lift now)" : "sticks -> AUTO COLLECT cancelled: scoop UP";
        }

        cin.pose = pose;
        // the scoop swings only with the robot still: sticks idle 0.3 s and (with a pose) measured still
        cin.still = stillZero;
        if (!Double.isNaN(liftReqT)) {
            if (stillZero && t > liftReqT) {
                liftReqT = Double.NaN;
                liftT = t;
                o.scoop = ScoopControl.Cmd.STOW;
                stowing = true;
                lastButton = "B -> scoop UP (robot held still for the swing)";
            } else if (t - liftReqT >= FlowerCollect.STILL_WAIT_S) {
                liftReqT = Double.NaN;
                lastButton = "B -> NOT lifted: the robot did not stop - press B again";
            }
        }
        boolean holdStill = stowing || !Double.isNaN(liftReqT);
        cin.rollerJam = rollerJam;
        cin.indexerJam = indexerJam;
        cin.idxVel = idxVel;
        cin.balls = balls;
        FlowerCollect.State before = collect.state();
        FlowerCollect.Out c = collect.update(t, cin);
        if (before != FlowerCollect.State.DONE && collect.state() == FlowerCollect.State.DONE) {
            o.rumbleMs = Math.max(o.rumbleMs, 300);
            lastButton = "collect ended: " + collect.endReason();
        }
        o.rollers = c.rollers;
        o.indexer = c.indexer;
        if (c.scoop != ScoopControl.Cmd.NONE) {
            o.scoop = c.scoop;
        }

        // ---------- drive ----------
        if (!live) {
            dpadDrive.stop();
        }
        if (holdStill || c.drive != null) {
            dpadDrive.stop();
            for (int i = 0; i < 4; i++) {
                o.drive[i] = holdStill ? 0 : c.drive[i];
            }
        } else {
            boolean leftStick = DriveMath.deadband(in.lx, cfg.stickDeadband) != 0
                    || DriveMath.deadband(in.ly, cfg.stickDeadband) != 0;
            dpadDrive.update(t, live && in.up, live && in.down, live && in.left, live && in.right, anyDpad, leftStick);
            double[] d = dpadDrive.engaged() ? dpadDrive.powers(in.rx, false, Double.NaN, Double.NaN, cfg)
                    : DriveMath.drive(in.lx, in.ly, in.rx, false, Double.NaN, 0, live && in.l3, cfg);
            // review 1: scoop down = no wheel above slowScale, whatever the input (D-pad 0.85, L3, sticks)
            double m = 0;
            for (double v : d) {
                m = Math.max(m, Math.abs(v));
            }
            double k = (collect.active() || scoopUnknown) && m > cfg.slowScale ? cfg.slowScale / m : 1.0;
            for (int i = 0; i < 4; i++) {
                o.drive[i] = d[i] * k;
            }
        }
        boolean zero = true;
        for (double v : o.drive) {
            zero &= v == 0;
        }
        if (!zero) {
            zeroSince = Double.NaN;
        } else if (Double.isNaN(zeroSince)) {
            zeroSince = t;
        }
        return o;
    }

    /** the scoop state is unknown (start of the OpMode, before the driver's B): A / X refused, drive capped */
    public boolean scoopUnknown() {
        return scoopUnknown;
    }

    /** what the last press did */
    public String lastButton() {
        return lastButton;
    }

    public static String[] help() {
        return new String[]{
                "START: scoop state UNKNOWN - drive clear of any FLOWER (slow), then B = lift it; A / X after that",
                "Sticks / D-pad: drive (robot-centric), HOLD L3 = slow",
                "A = AUTO COLLECT: square to the FLOWER, bumper ~6 in from it, hands off",
                "X = MANUAL COLLECT (scoop down + collector + indexer, you drive slowly), X again = stop",
                "B = CANCEL (near the FLOWER the scoop stays DOWN limp: back away, it lifts; B again = lift now)",
                "Y = clear JAM",
                "Never shoots: flywheel / kicker off, gate locked"
        };
    }
}
