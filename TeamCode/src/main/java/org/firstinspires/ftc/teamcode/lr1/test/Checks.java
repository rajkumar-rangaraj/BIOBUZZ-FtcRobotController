package org.firstinspires.ftc.teamcode.lr1.test;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.hardware.CRServoImplEx;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.VoltageUnit;
import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;
import org.firstinspires.ftc.teamcode.lr1.hw.LR1Hardware;
import org.firstinspires.ftc.teamcode.lr1.logic.CheckEvaluators;
import org.firstinspires.ftc.teamcode.lr1.logic.CheckResult;
import org.firstinspires.ftc.teamcode.lr1.logic.MecanumMix;
import org.firstinspires.ftc.teamcode.lr1.logic.MotorGuard;
import org.firstinspires.ftc.teamcode.lr1.logic.MotorRunStats;
import org.firstinspires.ftc.teamcode.lr1.logic.TurretMath;
import org.firstinspires.ftc.teamcode.lr1.subsystems.ProtectedMotor;
import org.firstinspires.ftc.teamcode.lr1.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.lr1.subsystems.Turret;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/** The LR1 component checks, in the order LR1AutoCheck runs them and LR1ComponentTest lists them. */
public final class Checks {
    private Checks() {
    }

    public static List<ComponentCheck> all(LR1Hardware hw, Turret turret) {
        List<ComponentCheck> list = new ArrayList<>();
        list.add(new BatteryCheck(hw));
        list.add(new HubsCheck(hw));
        for (String w : LR1Config.DRIVE) {
            list.add(new MotorCheck(hw, "Drive " + w.toUpperCase(Locale.US), w, LR1Config.TEST_DRIVE_POWER, true));
        }
        list.add(new DriveCheck(hw));
        list.add(new TurretCheck(hw, turret));
        list.add(new MotorCheck(hw, "Indexer", LR1Config.INDEXER, LR1Config.TEST_INDEXER_POWER, false));
        list.add(new MotorCheck(hw, "Rollers", LR1Config.ROLLERS, LR1Config.TEST_ROLLERS_POWER, false));
        list.add(new ShooterCheck(hw));
        list.add(new KickerCheck(hw));
        list.add(new ServoCheck(hw, "Blocker", LR1Config.BLOCKER, 0.6, false,
                LR1Config.BLOCKER_BLOCK_POS, LR1Config.BLOCKER_RETRACT_POS, LR1Config.BLOCKER_BLOCK_POS)
                .stopAt(LR1Config.BLOCKER_BLOCK_POS));
        list.add(new ServoCheck(hw, "Scoop", LR1Config.SCOOP, LR1Config.SCOOP_PWM_OFF_S + 0.3, true,
                LR1Config.SCOOP_STOW_POS, LR1Config.SCOOP_DEPLOY_POS, LR1Config.SCOOP_STOW_POS)
                .pwmOffAt(LR1Config.SCOOP_DEPLOY_POS, LR1Config.SCOOP_PWM_OFF_S)
                .holdAtEnd(LR1Config.SCOOP_STOW_POS));
        list.add(new PinpointCheck(hw));
        list.add(new CameraCheck(hw));
        return list;
    }

    static String fmt(String f, Object... a) {
        return String.format(Locale.US, f, a);
    }

    // ------------------------------------------------------------------------------------------------------------
    /** one motor: + power then - power, TEST_RUN_S each, current cut-off (MotorProtection) at TEST_CUTOFF_A */
    public static class MotorCheck extends ComponentCheck {
        private final String name;
        private final double power;
        private final boolean onBlocks;
        private final ProtectedMotor pm;
        private final MotorRunStats stats = new MotorRunStats(LR1Config.TEST_SPIN_UP_S);
        private int phase;        // 0 = +, 1 = pause, 2 = -, 3 = done
        private double phaseT;
        private CheckResult plus;

        public MotorCheck(LR1Hardware hw, String title, String name, double power, boolean onBlocks) {
            super(hw, title, name);
            this.name = name;
            this.power = power;
            this.onBlocks = onBlocks;
            this.pm = ProtectedMotor.forTest(name, hw.motorByName(name), LR1Config.TEST_CUTOFF_A);
        }

        @Override
        public Needs needs() {
            return onBlocks ? Needs.ON_BLOCKS : Needs.NOTHING;
        }

        @Override
        public void start(double t) {
            super.start(t);
            pm.guard.reset();
            phase = 0;
            phaseT = t;
            plus = null;
            stats.start(t, pm.ticks());
        }

        @Override
        public boolean update(double t) {
            double cmd = phase == 0 ? power : phase == 2 ? -power : 0;
            pm.set(t, cmd, true);
            if (phase == 0 || phase == 2) {
                stats.sample(t, pm.ticks(), pm.vel(), pm.lastAmps());
            }
            if (pm.jammed()) {
                stop();
                result = CheckResult.worst(evaluate(cmd), CheckResult.fail("MotorProtection cut-off: %s",
                        pm.guard.lastReason()));
                status = "CUT OFF";
                return true;
            }
            status = phase == 0 ? fmt("+%.2f", power) : phase == 1 ? "pause" : fmt("-%.2f", power);
            double inPhase = t - phaseT;
            if (phase == 0 && inPhase >= LR1Config.TEST_RUN_S) {
                plus = evaluate(power);
                phase = 1;
                phaseT = t;
            } else if (phase == 1 && inPhase >= 0.4) {
                phase = 2;
                phaseT = t;
                stats.start(t, pm.ticks());
            } else if (phase == 2 && inPhase >= LR1Config.TEST_RUN_S) {
                stop();
                result = CheckResult.worst(plus, evaluate(-power));
                status = "done";
                return true;
            }
            return false;
        }

        private CheckResult evaluate(double p) {
            return CheckEvaluators.motorRun(p, stats.deltaTicks(), stats.avgVel(), LR1Config.freeTicksPerS(name),
                    stats.peakAmps(), LR1Config.testMaxAmps(name), LR1Config.TEST_MIN_SPEED_FRAC);
        }

        @Override
        public void stop() {
            pm.stop();
        }

        @Override
        public List<String> live() {
            List<String> l = new ArrayList<>();
            DcMotorEx m = pm.motor();
            if (m != null) {
                double vel = m.getVelocity();
                l.add(fmt("Direction %s  power %.2f", m.getDirection(), m.getPower()));
                l.add(fmt("Encoder %d ticks  %.0f t/s (%.0f%% of free %.0f)", m.getCurrentPosition(), vel,
                        100 * Math.abs(vel) / LR1Config.freeTicksPerS(name), LR1Config.freeTicksPerS(name)));
                l.add(fmt("Current %.2f A (limit %.1f, cut-off %.1f)  guard %s", LR1Hardware.amps(m),
                        LR1Config.testMaxAmps(name), LR1Config.TEST_CUTOFF_A, pm.guard.state()));
            }
            return l;
        }
    }

    // ------------------------------------------------------------------------------------------------------------
    /** all four wheels: forward, back, left, right, turn CCW, turn CW (mecanum mix); every wheel sign must match */
    public static class DriveCheck extends ComponentCheck {
        private final ProtectedMotor[] wheels = new ProtectedMotor[4];
        private final MecanumMix.Motion[] motions = MecanumMix.Motion.values();
        private int idx;
        private boolean pausing;
        private double phaseT;
        private final double[] startTicks = new double[4];

        public DriveCheck(LR1Hardware hw) {
            super(hw, "Drive all directions", LR1Config.FL, LR1Config.FR, LR1Config.BL, LR1Config.BR);
            for (int i = 0; i < 4; i++) {
                wheels[i] = ProtectedMotor.forTest(MecanumMix.WHEELS[i], hw.motorByName(MecanumMix.WHEELS[i]),
                        LR1Config.TEST_CUTOFF_A);
            }
        }

        @Override
        public String missing() {
            for (ProtectedMotor w : wheels) {
                if (w.present()) {
                    return null;                       // a partial drivetrain still runs: missing wheels are SKIP
                }
            }
            return "not configured: fl, fr, bl, br";
        }

        @Override
        public Needs needs() {
            return Needs.ON_BLOCKS;
        }

        @Override
        public String expected() {
            return "FL FR BL BR signs: fwd ++++, left -++-, CCW -+-+";
        }

        @Override
        public void start(double t) {
            super.start(t);
            idx = 0;
            pausing = false;
            phaseT = t;
            for (ProtectedMotor w : wheels) {
                w.guard.reset();
            }
            mark();
        }

        private void mark() {
            for (int i = 0; i < 4; i++) {
                startTicks[i] = wheels[i].ticks();
            }
        }

        @Override
        public boolean update(double t) {
            MecanumMix.Motion m = motions[idx];
            double[] p = m.powers(LR1Config.TEST_DRIVE_POWER);
            for (int i = 0; i < 4; i++) {
                wheels[i].set(t, pausing ? 0 : p[i], true);
                if (wheels[i].jammed()) {
                    stop();
                    result = CheckResult.worst(result, CheckResult.fail("%s MotorProtection cut-off: %s during %s",
                            MecanumMix.WHEELS[i], wheels[i].guard.lastReason(), m));
                    status = "CUT OFF";
                    return true;
                }
            }
            status = (pausing ? "pause after " : "") + m;
            if (!pausing && t - phaseT >= LR1Config.TEST_RUN_S) {
                double[] d = new double[4];
                for (int i = 0; i < 4; i++) {
                    d[i] = wheels[i].present() ? wheels[i].ticks() - startTicks[i] : Double.NaN;
                }
                result = CheckResult.worst(result, CheckEvaluators.driveMotion(m, d));
                pausing = true;
                phaseT = t;
            } else if (pausing && t - phaseT >= 0.4) {
                idx++;
                if (idx >= motions.length) {
                    stop();
                    status = "done";
                    return true;
                }
                pausing = false;
                phaseT = t;
                mark();
            }
            return false;
        }

        @Override
        public void stop() {
            for (ProtectedMotor w : wheels) {
                w.stop();
            }
        }

        @Override
        public List<String> live() {
            List<String> l = new ArrayList<>();
            for (int i = 0; i < 4; i++) {
                DcMotorEx w = wheels[i].motor();
                l.add(w == null ? MecanumMix.WHEELS[i] + ": MISSING" : fmt("%s %s p %.2f  enc %d  %.0f t/s  %.2f A",
                        MecanumMix.WHEELS[i], w.getDirection(), w.getPower(), w.getCurrentPosition(), w.getVelocity(),
                        LR1Hardware.amps(w)));
            }
            return l;
        }
    }

    // ------------------------------------------------------------------------------------------------------------
    /** turret: low power, mark -> mark + 30 -> mark - 30 -> mark, inside the soft limits; needs the manual zero */
    public static class TurretCheck extends ComponentCheck {
        private final Turret turret;
        private final double[] targets = {
                LR1Config.TURRET_MARK_DEG + LR1Config.TEST_TURRET_SWING_DEG,
                LR1Config.TURRET_MARK_DEG - LR1Config.TEST_TURRET_SWING_DEG,
                LR1Config.TURRET_MARK_DEG};
        private static final double TOL_DEG = 4.0, LEG_TIMEOUT_S = 3.0, SETTLE_S = 0.3;
        private int leg;
        private double legT, legStartDeg, peakAmps, settleSince;

        public TurretCheck(LR1Hardware hw, Turret turret) {
            super(hw, "Turret (low power, soft limits)", LR1Config.TURRET);
            this.turret = turret;
        }

        @Override
        public Needs needs() {
            return Needs.TURRET_ZERO;
        }

        @Override
        public String expected() {
            return "+ = angle UP (CCW from above, CHECK); zero = alignment mark = 0 deg (shooter over the intake)";
        }

        @Override
        public void start(double t) {
            super.start(t);
            turret.guard().reset();
            leg = 0;
            startLeg(t);
        }

        private void startLeg(double t) {
            legT = t;
            legStartDeg = turret.deg();
            peakAmps = Double.NaN;
            settleSince = Double.NaN;
        }

        @Override
        public boolean update(double t) {
            double deg = turret.deg();
            double err = targets[leg] - deg;
            double p = Math.abs(err) < TOL_DEG / 2 ? 0
                    : TurretMath.minPowerP(err, 0.01, LR1Config.TEST_TURRET_POWER);
            turret.drive(t, p, true);
            double a = turret.lastAmps();
            if (!Double.isNaN(a)) {
                peakAmps = Double.isNaN(peakAmps) ? a : Math.max(peakAmps, a);
            }
            status = fmt("leg %d: to %.0f deg", leg + 1, targets[leg]);
            if (turret.guard().faulted()) {
                stop();
                result = CheckResult.worst(result, CheckResult.fail("%s", turret.guard().reason()));
                status = "FAULT";
                return true;
            }
            boolean inTol = Math.abs(err) <= TOL_DEG;
            CheckResult progress = CheckEvaluators.turretLegProgress(t - legT, deg - legStartDeg,
                    targets[leg] - legStartDeg);
            if (progress != null) {
                stop();
                result = CheckResult.worst(result, progress);
                status = "FAULT";
                return true;
            }
            settleSince = inTol ? (Double.isNaN(settleSince) ? t : settleSince) : Double.NaN;
            boolean settled = inTol && t - settleSince >= SETTLE_S;
            if (settled || t - legT >= LEG_TIMEOUT_S) {
                double dir = Math.signum(targets[leg] - legStartDeg);
                result = CheckResult.worst(result, CheckEvaluators.turretMove(dir, legStartDeg, turret.deg(),
                        targets[leg], TOL_DEG, peakAmps, LR1Config.testMaxAmps(LR1Config.TURRET)));
                leg++;
                if (leg >= targets.length || result.failed()) {
                    stop();
                    status = "done";
                    return true;
                }
                startLeg(t);
            }
            return false;
        }

        @Override
        public void stop() {
            turret.stop();
        }

        @Override
        public List<String> live() {
            List<String> l = new ArrayList<>();
            DcMotorEx m = turret.motor();
            if (m == null) {
                return l;
            }
            l.add(turret.zeroed() ? fmt("Angle %.1f deg  (limits %.0f .. %.0f, mark %.0f)  %.0f deg/s", turret.deg(),
                    TurretMath.MIN_DEG, TurretMath.MAX_DEG, TurretMath.MARK_DEG, turret.velDegS())
                    : "NOT ZEROED: turn the turret by hand to the alignment mark, then press X");
            l.add(fmt("Encoder %d ticks (%.3f ticks/deg)  power %.2f  %.2f A", m.getCurrentPosition(),
                    TurretMath.TICKS_PER_DEG, m.getPower(), LR1Hardware.amps(m)));
            l.add("Guard: " + turret.guard().reason());
            return l;
        }
    }

    // ------------------------------------------------------------------------------------------------------------
    /** flywheel: software controller to TEST_SHOOTER_RPM, must be ready (1.5 % for 60 ms) within TEST_SHOOTER_READY_S */
    public static class ShooterCheck extends ComponentCheck {
        private final Shooter shooter;
        private final MotorGuard guard = new MotorGuard();
        private double readyAt, peakAtSpeed, lastAmps = Double.NaN;
        private static final double HOLD_S = 0.8;

        public ShooterCheck(LR1Hardware hw) {
            super(hw, "Shooter flywheel", LR1Config.SHOOTER);
            shooter = new Shooter(hw.shooter);
            guard.cutoffA = 9.0;          // a stalled 6000 RPM motor: spin-up current is high but short
            guard.taperA = 100;           // no taper: the controller needs full power to spin up
            guard.cutoffS = 0.5;
            guard.stallPower = 0.3;
            guard.stallS = 0.5;
            guard.retries = 0;
        }

        @Override
        public void start(double t) {
            super.start(t);
            guard.reset();
            shooter.resetForNewTest();
            shooter.setTargetRpm(LR1Config.TEST_SHOOTER_RPM);
            readyAt = Double.NaN;
            peakAtSpeed = Double.NaN;
        }

        @Override
        public boolean update(double t) {
            double p = shooter.update(t, hw.volts());
            lastAmps = LR1Hardware.amps(hw.shooter);
            if (shooter.faulted()) {
                stop();
                result = CheckResult.fail("%s", shooter.faultReason());
                status = "FAULT";
                return true;
            }
            if (guard.update(t, p, lastAmps, hw.shooter.getVelocity()) == 0 && guard.state() == MotorGuard.State.JAM) {
                stop();
                result = CheckResult.fail("MotorProtection cut-off: %s (belt jammed / flywheel blocked?)",
                        guard.lastReason());
                status = "CUT OFF";
                return true;
            }
            double el = t - t0;
            if (Double.isNaN(readyAt) && shooter.ready()) {
                readyAt = el;
            }
            if (!Double.isNaN(readyAt) && !Double.isNaN(lastAmps)) {
                peakAtSpeed = Double.isNaN(peakAtSpeed) ? lastAmps : Math.max(peakAtSpeed, lastAmps);
            }
            status = Double.isNaN(readyAt) ? "spinning up" : "holding speed";
            boolean done = !Double.isNaN(readyAt) ? el - readyAt >= HOLD_S : el >= LR1Config.TEST_SHOOTER_READY_S;
            if (done) {
                double rpm = shooter.rpm();
                stop();
                result = CheckEvaluators.shooterSpinUp(readyAt, LR1Config.TEST_SHOOTER_READY_S, peakAtSpeed,
                        LR1Config.testMaxAmps(LR1Config.SHOOTER), rpm, LR1Config.TEST_SHOOTER_RPM);
                status = "done (coasting down - FLOAT)";
                return true;
            }
            return false;
        }

        @Override
        public void stop() {
            shooter.stop();
        }

        @Override
        public List<String> live() {
            List<String> l = new ArrayList<>();
            DcMotorEx m = hw.shooter;
            if (m != null) {
                l.add(fmt("Target %.0f RPM   now %.0f RPM   ready %s", shooter.targetRpm(), shooter.rpm(),
                        shooter.ready() ? "YES" : "no"));
                l.add(fmt("Encoder %d ticks  %.0f t/s  power %.2f  %.2f A", m.getCurrentPosition(), m.getVelocity(),
                        m.getPower(), LR1Hardware.amps(m)));
            }
            return l;
        }
    }

    // ------------------------------------------------------------------------------------------------------------
    /** kicker CR servo: + then -, no sensor (a person watches) */
    public static class KickerCheck extends ComponentCheck {
        private static final double RUN_S = 1.0;

        public KickerCheck(LR1Hardware hw) {
            super(hw, "Kicker (CR servo)", LR1Config.KICKER);
        }

        @Override
        public boolean needsConfirm() {
            return true;
        }

        @Override
        public void start(double t) {
            super.start(t);
            LR1Hardware.pwm(hw.kicker, true);
        }

        @Override
        public boolean update(double t) {
            double el = t - t0;
            double p = el < RUN_S ? LR1Config.TEST_KICKER_POWER : el < RUN_S + 0.3 ? 0
                    : el < 2 * RUN_S + 0.3 ? -LR1Config.TEST_KICKER_POWER : 0;
            hw.kicker.setPower(p);
            status = p > 0 ? "+ (ball UP)" : p < 0 ? "- (back)" : "pause";
            if (el >= 2 * RUN_S + 0.3) {
                stop();
                boolean on = !(hw.kicker instanceof CRServoImplEx) || ((CRServoImplEx) hw.kicker).isPwmEnabled();
                result = CheckEvaluators.commandedOnly(on, "did it spin + = UP, then - = back? (Y yes / RB no)");
                status = "done";
                return true;
            }
            return false;
        }

        @Override
        public void stop() {
            if (hw.kicker != null) {
                hw.kicker.setPower(0);
            }
        }

        @Override
        public List<String> live() {
            List<String> l = new ArrayList<>();
            if (hw.kicker != null) {
                l.add(fmt("power %.2f  %s  %s", hw.kicker.getPower(), hw.kicker.getDirection(),
                        LR1Hardware.pwmState(hw.kicker)));
            }
            return l;
        }
    }

    // ------------------------------------------------------------------------------------------------------------
    /**
     * position servo: steps through positions, dwell each; the hub must report them; a person watches.
     * stopAt = where stop() always parks it (blocker: BLOCK). holdAtEnd = after a COMPLETE run it keeps holding there
     * (scoop: STOW, so it does not drop); an abort (B, chord released, exception) switches the PWM OFF. pwmOffPos:
     * after the move to that position has settled (settleS), PWM OFF so the servo does not stall against the
     * deploy-stop screw. A CHORD check aborts the moment the chord is released.
     */
    public static class ServoCheck extends ComponentCheck {
        private final String name;
        private final double dwellS;
        private final boolean chord;
        private final double[] positions;
        private double stopPos = Double.NaN, holdPos = Double.NaN, pwmOffPos = Double.NaN, settleS = 0;
        private boolean restingOff, completed;
        private double[] reported;
        private int idx;
        private double stepT;

        public ServoCheck(LR1Hardware hw, String title, String name, double dwellS, boolean chord, double... positions) {
            super(hw, title, name);
            this.name = name;
            this.dwellS = dwellS;
            this.chord = chord;
            this.positions = positions;
        }

        /** stop() commands this position instead of switching the PWM off */
        public ServoCheck stopAt(double pos) {
            stopPos = pos;
            return this;
        }

        /**
         * after a COMPLETE run stop() keeps holding this position (scoop: STOW, it must not drop); after an abort
         * (B, chord released, exception) the PWM goes OFF instead
         */
        public ServoCheck holdAtEnd(double pos) {
            holdPos = pos;
            return this;
        }

        /** PWM off once the servo has settled at this position (it rests on a hard stop there) */
        public ServoCheck pwmOffAt(double pos, double settle) {
            pwmOffPos = pos;
            settleS = settle;
            return this;
        }

        @Override
        public Needs needs() {
            return chord ? Needs.CHORD : Needs.NOTHING;
        }

        @Override
        public boolean needsConfirm() {
            return true;
        }

        @Override
        public void start(double t) {
            super.start(t);
            reported = new double[positions.length];
            idx = 0;
            stepT = t;
            restingOff = false;
            completed = false;
            Servo s = hw.servoByName(name);
            if (chord && !chordHeld) {
                result = CheckResult.skip("chord LB + RB + A not held");
                return;
            }
            hw.servoTo(s, positions[0]);
        }

        @Override
        public boolean update(double t) {
            if (result != null) {
                return true;
            }
            Servo s = hw.servoByName(name);
            if (chord && !chordHeld) {
                stop();
                result = CheckResult.skip("chord released: %s stopped (PWM off) at step %d", title, idx + 1);
                status = "ABORTED";
                return true;
            }
            status = fmt("position %d/%d: %.2f%s", idx + 1, positions.length, positions[idx],
                    chord ? "  - keep holding LB + RB + A" : "");
            if (!Double.isNaN(pwmOffPos) && positions[idx] == pwmOffPos && t - stepT >= settleS && !restingOff) {
                hw.servoOff(s);
                restingOff = true;
            }
            if (t - stepT >= dwellS) {
                reported[idx] = s.getPosition();
                idx++;
                if (idx >= positions.length) {
                    boolean on = !(s instanceof ServoImplEx) || ((ServoImplEx) s).isPwmEnabled();
                    result = CheckEvaluators.servoPositions(on, positions, reported);
                    completed = true;
                    status = "done";
                    return true;
                }
                restingOff = false;
                hw.servoTo(s, positions[idx]);
                stepT = t;
            }
            return false;
        }

        @Override
        public void stop() {
            Servo s = hw.servoByName(name);
            if (s == null) {
                return;
            }
            if (!Double.isNaN(stopPos)) {
                hw.servoTo(s, stopPos);
            } else if (completed && positions[positions.length - 1] == holdPos) {
                return;                                   // already holding there (scoop resting at STOW)
            } else if (completed && !Double.isNaN(holdPos)) {
                hw.servoTo(s, holdPos);
            } else {
                hw.servoOff(s);                           // abort mid-swing: limp, never keep driving
            }
        }

        @Override
        public List<String> live() {
            List<String> l = new ArrayList<>();
            Servo s = hw.servoByName(name);
            if (s != null) {
                StringBuilder sb = new StringBuilder();
                for (double p : positions) {
                    sb.append(fmt(" %.2f", p));
                }
                l.add(fmt("position %.3f (= %.0f deg of 300)  %s   sequence:%s", s.getPosition(),
                        s.getPosition() * LR1Config.SERVO_RANGE_DEG, LR1Hardware.pwmState(s), sb));
            }
            return l;
        }
    }

    // ------------------------------------------------------------------------------------------------------------
    /** Pinpoint standing still: READY and no drift (the guided push test is LR1PinpointTest) */
    public static class PinpointCheck extends ComponentCheck {
        private static final double WAIT_S = 0.6, MEASURE_S = 1.5;
        private double x0, y0, h0;
        private boolean started;

        public PinpointCheck(LR1Hardware hw) {
            super(hw, "Pinpoint (still)", LR1Config.PINPOINT);
        }

        @Override
        public String expected() {
            return "push forward = X up, push LEFT = Y up, CCW = heading up (LR1PinpointTest)";
        }

        @Override
        public void start(double t) {
            super.start(t);
            started = false;
        }

        @Override
        public boolean update(double t) {
            GoBildaPinpointDriver p = hw.pinpoint;
            p.update();
            double el = t - t0;
            boolean ready = p.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY;
            status = "keep the robot STILL";
            if (!started && el >= WAIT_S) {
                x0 = p.getPosX(DistanceUnit.MM);
                y0 = p.getPosY(DistanceUnit.MM);
                h0 = p.getHeading(AngleUnit.DEGREES);
                started = true;
            }
            if (el >= WAIT_S + MEASURE_S) {
                double drift = Math.hypot(p.getPosX(DistanceUnit.MM) - x0, p.getPosY(DistanceUnit.MM) - y0);
                double dh = Math.abs(TurretMath.wrap180(p.getHeading(AngleUnit.DEGREES) - h0));
                result = CheckEvaluators.pinpointStill(ready, drift, dh);
                status = "done";
                return true;
            }
            return false;
        }

        @Override
        public void stop() {
        }

        @Override
        public List<String> live() {
            List<String> l = new ArrayList<>();
            GoBildaPinpointDriver p = hw.pinpoint;
            if (p != null) {
                l.add(fmt("Status %s  %.0f Hz", p.getDeviceStatus(), p.getFrequency()));
                l.add(fmt("Pods raw X %d  Y %d", p.getEncoderX(), p.getEncoderY()));
                l.add(fmt("Pose x %.1f  y %.1f mm  h %.1f deg", p.getPosX(DistanceUnit.MM), p.getPosY(DistanceUnit.MM),
                        p.getHeading(AngleUnit.DEGREES)));
                l.add(fmt("Offsets X pod %+.0f mm (left +), Y pod %+.0f mm (fwd +), 4-bar pods",
                        LR1Config.PINPOINT_X_POD_OFFSET_MM, LR1Config.PINPOINT_Y_POD_OFFSET_MM));
            }
            return l;
        }
    }

    // ------------------------------------------------------------------------------------------------------------
    /** C270 on the turret: must stream within 5 s at a usable frame rate */
    public static class CameraCheck extends ComponentCheck {
        private static final double OPEN_S = 5.0, FPS_S = 1.5;
        private VisionPortal portal;
        private double streamingAt;

        public CameraCheck(LR1Hardware hw) {
            super(hw, "Camera (C270)", LR1Config.WEBCAM);
        }

        @Override
        public String expected() {
            return "streams (see the Driver Station camera stream); AprilTags readable";
        }

        @Override
        public void start(double t) {
            super.start(t);
            streamingAt = Double.NaN;
            try {
                portal = new VisionPortal.Builder()
                        .setCamera(hw.webcam)
                        .addProcessor(AprilTagProcessor.easyCreateWithDefaults())
                        .build();
            } catch (RuntimeException e) {
                portal = null;
                status = "open failed: " + e.getMessage();
            }
        }

        @Override
        public boolean update(double t) {
            double el = t - t0;
            boolean streaming = portal != null && portal.getCameraState() == VisionPortal.CameraState.STREAMING;
            if (streaming && Double.isNaN(streamingAt)) {
                streamingAt = el;
            }
            if (portal != null) {
                status = "camera " + portal.getCameraState();
            }
            boolean done = portal == null || (Double.isNaN(streamingAt) ? el >= OPEN_S : el - streamingAt >= FPS_S);
            if (done) {
                double fps = streaming ? portal.getFps() : 0;
                result = CheckEvaluators.camera(streaming, fps);
                stop();
                status = "done";
                return true;
            }
            return false;
        }

        @Override
        public void stop() {
            if (portal != null) {
                portal.close();
                portal = null;
            }
        }

        @Override
        public List<String> live() {
            List<String> l = new ArrayList<>();
            if (portal != null) {
                l.add(fmt("%s  %.1f fps", portal.getCameraState(), portal.getFps()));
            }
            return l;
        }
    }

    // ------------------------------------------------------------------------------------------------------------
    public static class BatteryCheck extends ComponentCheck {
        public BatteryCheck(LR1Hardware hw) {
            super(hw, "Battery voltage");
        }

        @Override
        public String expected() {
            return fmt(">= %.1f V before a match, never run below %.1f V", LR1Config.BATTERY_OK_V,
                    LR1Config.BATTERY_MIN_V);
        }

        @Override
        public boolean update(double t) {
            result = CheckEvaluators.battery(hw.volts());
            status = "done";
            return true;
        }

        @Override
        public void stop() {
        }

        @Override
        public List<String> live() {
            List<String> l = new ArrayList<>();
            l.add(fmt("%.2f V", hw.volts()));
            return l;
        }
    }

    // ------------------------------------------------------------------------------------------------------------
    public static class HubsCheck extends ComponentCheck {
        public HubsCheck(LR1Hardware hw) {
            super(hw, "Hubs (Control + Expansion)");
        }

        @Override
        public String expected() {
            return LR1Config.CONTROL_HUB + " + " + LR1Config.EXPANSION_HUB + " (RS485 address 2)";
        }

        @Override
        public boolean update(double t) {
            double[] v = new double[hw.hubs.size()];
            for (int i = 0; i < v.length; i++) {
                v[i] = hw.hubs.get(i).getInputVoltage(VoltageUnit.VOLTS);
            }
            result = CheckEvaluators.hubs(v.length, LR1Config.HUB_COUNT, v);
            status = "done";
            return true;
        }

        @Override
        public void stop() {
        }

        @Override
        public List<String> live() {
            List<String> l = new ArrayList<>();
            for (LynxModule h : hw.hubs) {
                l.add(fmt("%s (addr %d)  %.2f V  %.2f A total", h.getDeviceName(), h.getModuleAddress(),
                        h.getInputVoltage(VoltageUnit.VOLTS), h.getCurrent(
                                org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit.AMPS)));
            }
            return l;
        }
    }
}
