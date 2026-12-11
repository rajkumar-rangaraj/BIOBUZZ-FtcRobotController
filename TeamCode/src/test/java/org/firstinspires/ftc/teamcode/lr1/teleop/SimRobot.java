package org.firstinspires.ftc.teamcode.lr1.teleop;

import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;
import org.firstinspires.ftc.teamcode.lr1.logic.MotorGuard;
import org.firstinspires.ftc.teamcode.lr1.logic.ReadyGate;
import org.firstinspires.ftc.teamcode.lr1.logic.TurretMath;

import java.util.ArrayList;
import java.util.List;

/**
 * Pure-Java fake LR1 for the TeleOp tests (a fast software sim, not a physics model): pose scripted by the test,
 * turret = power x 949 deg/s through TurretMath.limitPower, flywheel = first order + a 6.6 % dip per shot, indexer
 * balls on a 1-D path (nip = 0 mm, top = nipToKicker pitches) that stall when compacted, roller grips and nip
 * entries with current steps + speed dips, the real MotorGuard on the indexer (stall rule 0.15) so a pack check
 * that runs too long would JAM. It also checks the safety rules every step (see {@link #violations}).
 */
class SimRobot {
    final TeleOpConfig cfg;
    final double dt = 0.02;
    double t = 0;

    // pose (scripted)
    double x, y, h, vx, vy, omega;
    boolean healthy = true;

    // turret
    boolean turretZeroed = true;
    double turretDeg = TurretMath.MARK_DEG, turretRate = 0;
    org.firstinspires.ftc.teamcode.lr1.logic.TurretGuard.Fault turretFault =
            org.firstinspires.ftc.teamcode.lr1.logic.TurretGuard.Fault.NONE;
    boolean turretZeroTrusted = true;

    // flywheel
    double rpm = 0, rpmTarget = 0;
    final ReadyGate gate = new ReadyGate();
    boolean ready = false;

    // indexer + balls (mm along the path from the nip), top ball first
    final List<Double> balls = new ArrayList<>();
    double idxTicks = 0, idxVel = 0, idxAmps = 0, idxSent = 0;
    final MotorGuard idxGuard = new MotorGuard();
    double edgeStepUntil = -1;
    // rollers
    final List<Double> mouth = new ArrayList<>();     // times balls arrive in front of the intake
    boolean gripped = false;
    double gripT = Double.NaN, gripRollS = 0, rollerAmps = 0, rollerVel = 0, gripStepUntil = -1;
    boolean atNip = false;
    int rejected = 0;

    // kicker / blocker
    double retractSince = Double.NaN, kickOnTopS = 0;
    boolean retracted = false;
    int fired = 0, maxControlled = 0;
    final List<double[]> landings = new ArrayList<>();   // {x, y} of every shot at the CELL plane distance
    final List<String> violations = new ArrayList<>();

    SimRobot(TeleOpConfig cfg) {
        this.cfg = cfg;
        gate.tolFrac = LR1Config.SHOOTER_READY_TOL;
        gate.tolAbs = LR1Config.SHOOTER_READY_TOL_ABS_RPM;
        gate.holdS = LR1Config.SHOOTER_READY_HOLD_S;
        idxGuard.stallPower = LR1Config.INDEXER_STALL_POWER;
        FieldConstants.Pose s = FieldConstants.start(FieldConstants.Alliance.RED);
        x = s.x;
        y = s.y;
        h = s.headingRad;
    }

    double pitchTicks() {
        return cfg.ballPitchMm * cfg.indexerTicksPerMm;
    }

    double topMm() {
        return cfg.nipToKickerPitches * cfg.ballPitchMm;
    }

    TeleOpLogic.Inputs inputs(TeleOpLogic.Inputs in) {
        in.t = t;
        in.poseX = x;
        in.poseY = y;
        in.heading = h;
        in.vx = vx;
        in.vy = vy;
        in.poseHealthy = healthy;
        in.hasTurret = in.hasShooter = in.hasIndexer = in.hasRollers = in.hasKicker = in.hasBlocker = in.hasScoop = true;
        in.turretZeroed = turretZeroed;
        in.turretDeg = turretZeroed ? turretDeg : Double.NaN;
        in.turretVelDegS = turretRate;
        in.turretFaultKind = turretFault;
        in.turretFault = turretFault == org.firstinspires.ftc.teamcode.lr1.logic.TurretGuard.Fault.NONE ? null
                : "TURRET " + turretFault;
        in.turretZeroTrusted = turretZeroed && turretZeroTrusted;
        in.shooterRpm = rpm;
        in.shooterTargetRpm = rpmTarget;
        in.shooterReady = ready;
        in.idxTicks = idxTicks;
        in.idxVel = idxVel;
        in.idxAmps = idxAmps;
        in.idxSent = idxSent;
        in.indexerFault = idxGuard.state() == MotorGuard.State.JAM ? "INDEXER JAM" : null;
        in.rollerAmps = rollerAmps;
        in.rollerVel = rollerVel;
        return in;
    }

    /** apply one loop of commands and advance the world by dt */
    void step(TeleOpLogic.Outputs o, double shooterSetRpm) {
        for (double p : new double[]{o.turretPower, o.kicker, o.indexer, o.rollers, o.shooterRpm}) {
            if (!Double.isFinite(p)) {
                violations.add(String.format("t=%.2f NaN command", t));
            }
        }
        // blocker
        if (o.blockerRetract && !retracted) {
            retractSince = t;
        }
        if (!o.blockerRetract && retracted && (o.kicker != 0 || o.indexer > 0)) {
            violations.add(String.format("t=%.2f blocker closed while the feed runs", t));
        }
        retracted = o.blockerRetract;
        if (o.kicker != 0 && (!retracted || t - retractSince < LR1Config.BLOCKER_DWELL_S - 1e-9)) {
            violations.add(String.format("t=%.2f kicker before the blocker dwell", t));
        }
        if (o.kicker != 0 && !ready && rpm < rpmTarget * 0.9) {
            violations.add(String.format("t=%.2f kicker with the flywheel far from ready", t));
        }
        if (o.indexer > 0 && !TurretMath.inLoadRange(turretDeg)) {
            violations.add(String.format("t=%.2f indexer pushes outside the LOAD RANGE", t));
        }

        // turret
        double tp = TurretMath.limitPower(turretDeg, o.turretLimp ? 0 : o.turretPower, Double.NaN);
        turretRate = turretZeroed ? tp * 949.0 : 0;
        if (turretZeroed) {
            turretDeg += tp * 949.0 * dt;
        }
        if (turretDeg < TurretMath.MIN_DEG - 1 || turretDeg > TurretMath.MAX_DEG + 1) {         // 1 deg: the loop step
            violations.add(String.format("t=%.2f turret past a soft limit %.1f", t, turretDeg));
        }

        // flywheel
        rpmTarget = shooterSetRpm;
        rpm += (rpmTarget - rpm) * Math.min(1, dt / 0.25);
        ready = gate.update(t, rpm, rpmTarget);

        // rollers + grip + nip
        double rollers = o.rollers;
        rollerVel = rollers * 2800;
        rollerAmps = Math.abs(rollers) > 0 ? 0.5 : 0;
        if (!gripped && !atNip && !mouth.isEmpty() && mouth.get(0) <= t && rollers > 0) {
            mouth.remove(0);
            gripped = true;
            gripT = t;
            gripRollS = 0;
            gripStepUntil = t + 0.15;
        }
        if (gripped && rollers < 0) {
            gripped = false;                               // pushed back out of the mouth
            rejected++;
        } else if (gripped && rollers > 0) {
            gripRollS += dt;
            if (gripRollS >= 0.2) {
                gripped = false;
                atNip = true;
            }
        }
        if (t < gripStepUntil) {
            rollerAmps += 0.6;
            rollerVel *= 0.85;
        }

        // indexer
        double cmd = o.indexer;
        double sent = idxGuard.update(t, cmd, Double.NaN, idxVel);
        idxSent = sent;
        double free = sent * LR1Config.freeTicksPerS(LR1Config.INDEXER);
        double ds = free * dt / cfg.indexerTicksPerMm;
        if (atNip && sent > 0) {
            atNip = false;
            balls.add(0.0);
            edgeStepUntil = t + 0.10;
        }
        boolean moved = moveBalls(ds, o.kicker != 0 && retracted);
        boolean stalled = sent > 0 && !balls.isEmpty() && !moved;
        idxVel = stalled ? 0 : free;
        if (t < edgeStepUntil && sent > 0) {
            idxVel *= 0.9;
        }
        idxTicks += idxVel * dt;
        idxAmps = Math.abs(sent) > 0 ? (stalled ? 2.0 : 0.4) : 0;
        if (t < edgeStepUntil && sent > 0) {
            idxAmps += 0.5;
        }

        // kicker: the top ball at the kicker with the pin out leaves after 0.10 s of kicking
        if (!balls.isEmpty() && balls.get(0) >= topMm() - 1 && o.kicker != 0 && retracted) {
            kickOnTopS += dt;
            if (kickOnTopS >= 0.10) {
                balls.remove(0);
                kickOnTopS = 0;
                fire(o);
            }
        } else {
            kickOnTopS = 0;
        }
        int controlled = balls.size() + (gripped ? 1 : 0) + (atNip ? 1 : 0);
        maxControlled = Math.max(maxControlled, controlled);
        if (idxGuard.state() == MotorGuard.State.JAM) {
            violations.add(String.format("t=%.2f indexer JAM (MotorGuard) - a pack check ran into the stall rule", t));
        }

        // pose
        x += vx * dt;
        y += vy * dt;
        h += omega * dt;
        t += dt;
    }

    /** moves every ball by ds (mm); the top one stops at the kicker (unless kicked), the others on the ball above */
    private boolean moveBalls(double ds, boolean kicking) {
        boolean moved = false;
        double limit = kicking ? Double.MAX_VALUE : topMm();
        for (int i = 0; i < balls.size(); i++) {
            double s = balls.get(i);
            double n = ds >= 0 ? Math.min(s + ds, limit) : Math.max(0, s + ds);
            if (Math.abs(n - s) > 1e-9) {
                moved = true;
            }
            balls.set(i, n);
            limit = n - cfg.ballPitchMm;
        }
        return moved;
    }

    /** the range the flywheel throws at (in): the test sets it from the solver (the table is the shooter model) */
    double rangeIn = Double.NaN;

    private void fire(TeleOpLogic.Outputs o) {
        fired++;
        org.firstinspires.ftc.teamcode.lr1.logic.ShotTable tbl = org.firstinspires.ftc.teamcode.lr1.logic.ShotTable.lr1();
        double dist = rangeIn, tof = tbl.tofAt(dist);
        // the ball leaves the turret axis; the table range is axis distance - 42 mm. Release velocity along the
        // turret (in the robot's frame) + the robot's own velocity
        double dir = h + Math.toRadians(turretDeg);
        double ax = x + Math.cos(h) * cfg.turretAxisFwdIn, ay = y + Math.sin(h) * cfg.turretAxisFwdIn;
        double range = dist + cfg.tableAxisOffsetIn;
        double bx = ax + (Math.cos(dir) * range / tof + vx) * tof;
        double by = ay + (Math.sin(dir) * range / tof + vy) * tof;
        landings.add(new double[]{bx, by});
        rpm *= 1 - 0.066;
    }
    int held() {
        return balls.size();
    }
}
