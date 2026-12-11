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
    double dt = 0.02;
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
    double rpm = 0, rpmTarget = 0, rpmSeen = 0;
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
        rpmSeen = rpm;
        in.shooterTargetRpm = rpmTarget;
        in.shooterReady = ready;
        // realism: the hub reading is one loop old (bulk read before the last loop's command took effect)
        in.idxTicks = realism && !lagTicks.isEmpty() ? lagTicks.peekFirst() : idxTicks;
        in.idxVel = realism && !lagVel.isEmpty() ? lagVel.peekFirst() : idxVel;
        in.idxAmps = idxAmps;
        in.idxSent = idxSent;
        in.indexerFault = idxGuard.state() == MotorGuard.State.JAM ? "INDEXER JAM" : null;
        // the speed of the loop-start bulk read and the power sent last loop
        in.rollerVel = rollerVelReported;
        in.rollerApplied = rollerSent;
        if (rollerReadLag) {
            // like ProtectedMotor.set(): the current (and the speed / power with it) was read one loop earlier,
            // BEFORE that loop's write - under the power of the step before
            in.rollerAmps = prevRollerAmps;
            in.rollerSampleVel = prevRollerVel;
            in.rollerAmpsPower = prevRollerSent;
            if (rollerStamps) {
                in.rollerAmpsCmd = prevRollerCmd;
                in.rollerAmpsT = prevRollerReadT;
                in.rollerAmpsSegT0 = prevRollerSegT0;
            }
        } else {
            in.rollerAmps = rollerAmps;
            in.rollerSampleVel = rollerVelReported;
            in.rollerAmpsPower = rollerSent;
        }
        in.rollerFault = rollerGuard.state() == MotorGuard.State.JAM ? "ROLLER JAM" : null;
        in.rollerTaper = rollerReadLag && prevRollerTaperRd != null ? prevRollerTaperRd[6] != 0
                : rollerGuard.state() == MotorGuard.State.TAPER;
        return in;
    }

    /** apply one loop of commands and advance the world by dt */
    void step(TeleOpLogic.Outputs o, double shooterSetRpm) {
        lagTicks.addLast(idxTicks);
        lagVel.addLast(idxVel);
        while (lagTicks.size() > Math.max(1, idxLagLoops)) {
            lagTicks.removeFirst();
            lagVel.removeFirst();
        }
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
        if (!o.blockerRetract && retracted && manualLockRule) {
            // review round 1 (MANUAL hold-to-shoot): a LOCK on a moving stack (|v| >= 45) is allowed only from
            // manualLockMaxS after the feed (kicker + indexer) commands went to 0 - never earlier
            if (Math.abs(idxVel) >= manualStillTps && t - lastFeedCmdT < manualLockMaxS - 1e-9) {
                violations.add(String.format("t=%.2f blocker locked on a moving stack (%.0f t/s) %.2f s after the feed"
                        + " stopped", t, idxVel, t - lastFeedCmdT));
            }
            // review round 2: the kicker (no feedback) coasts manualKickerCoastS after its last powered command
            if (t - lastKickerCmdT < manualKickerCoastS - 1e-9 && t - lastFeedCmdT < manualLockMaxS - 1e-9) {
                violations.add(String.format("t=%.2f blocker locked %.2f s after the kicker's last power (coast %.2f s)",
                        t, t - lastKickerCmdT, manualKickerCoastS));
            }
        } else if (!o.blockerRetract && retracted) {
            // coast: the kicker has no feedback (its command must have been off for the still time and it must
            // have stopped), the indexer and the balls are real motion
            if (t - kickerOffT < BLOCK_STILL_S - 1e-9 || kickerMoving()) {
                violations.add(String.format("t=%.2f blocker closed %.2f s after the kicker stopped", t, t - kickerOffT));
            }
            if (Math.abs(idxVel) >= 20 || t - lastFeedMoveT < BLOCK_STILL_S - 1e-9) {
                violations.add(String.format("t=%.2f blocker closed %.2f s after the last feed movement", t,
                        t - lastFeedMoveT));
            }
        }
        if (o.kicker != 0) {
            kickerOn = true;
        } else if (kickerOn) {
            kickerOn = false;
            kickerOffT = t;
        }
        retracted = o.blockerRetract;
        if (manualLockRule && (o.kicker != 0 || o.indexer > 0)
                && (!retracted || t - retractSince < manualOpenDelayS - 1e-9)) {
            violations.add(String.format("t=%.2f feed before the gate had %.2f s to open", t, manualOpenDelayS));
        }
        if (o.kicker != 0 || o.indexer > 0) {
            lastFeedCmdT = t;
        }
        if (o.kicker != 0) {
            lastKickerCmdT = t;
        }
        if (o.kicker != 0 && !ball1OnKicker && (!retracted || t - retractSince < LR1Config.BLOCKER_DWELL_S - 1e-9)) {
            violations.add(String.format("t=%.2f kicker before the blocker dwell", t));
        }
        // judged on the speed the logic SAW (a ball fired in this very step lowers rpm after the decision)
        if (o.kicker != 0 && !ready && rpmSeen < rpmTarget * kickFloorFrac) {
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
        // the real MotorGuard on the rollers too (a stall / over-current: OFF for 0.5 s, then a retry)
        boolean stalledNow = t < rollerStallUntil;
        // like ProtectedMotor.set(): the current is read (before the write) only when the logic asked for it - else
        // NaN reaches the guard and the next logic loop
        double ampsRead = !rollerReadLag || o.readRollerAmps ? rollerAmps : Double.NaN;
        // the reading reaches the logic rollerReadLagLoops loops later (1 = ProtectedMotor's read-before-write)
        // ... with its stamps like ProtectedMotor: the command in effect, the read time, when that command went on
        double[] reading = {ampsRead, rollerVelReported, rollerSent, simRollerCmd, t, simRollerCmdSince, 0};
        rollerReadQueue.addLast(reading);
        while (rollerReadQueue.size() > Math.max(1, rollerReadLagLoops)) {
            rollerReadQueue.removeFirst();
        }
        double[] rd = rollerReadQueue.peekFirst();
        prevRollerAmps = rd[0];
        prevRollerVel = rd[1];
        prevRollerSent = rd[2];
        prevRollerCmd = rd[3];
        prevRollerReadT = rd[4];
        prevRollerSegT0 = rd[5];
        prevRollerTaperRd = rd;
        double prevSent = rollerSent;
        double rollers = rollerGuard.update(t, o.rollers, ampsRead, rollerVel);
        reading[6] = rollerGuard.state() == MotorGuard.State.TAPER ? 1 : 0;   // the taper decided from this reading
        // like ProtectedMotor: a new output segment when the command changes or the output goes 0 <-> nonzero (retry)
        if (o.rollers != simRollerCmd || (prevSent == 0) != (rollers == 0) || Double.isNaN(simRollerCmdSince)) {
            simRollerCmdSince = t;
        }
        simRollerCmd = o.rollers;
        rollerSent = rollers;
        boolean turning = rollers != 0 && !stalledNow;
        // free speed = rollerFreeSpeedFrac x the motor spec (a real roller is slower), first-order spin-up
        double targetVel = turning ? rollers * 2800 * rollerFreeSpeedFrac : 0;
        final double freeVel = targetVel;
        rollerAmps = Math.abs(rollers) > 0 ? 0.2 + Math.abs(rollers) + rollerFreeAmpsExtra : 0;   // 0.5 A at 0.3
        if (rollerLoad && turning) {
            rollerAmps += rollerLoadAmps;                  // a steady extra load (e.g. a ball pressed against them)
            targetVel *= rollerLoadSpeed;
        }
        if (!gripped && !atNip && !mouth.isEmpty() && mouth.get(0) <= t && rollers > 0 && turning) {
            mouth.remove(0);
            gripped = true;
            gripT = t;
            gripRollS = 0;
            gripStepUntil = t + 0.15;
        }
        if (gripped && rollers < 0) {
            gripped = false;                               // pushed back out of the mouth
            rejected++;
        } else if (gripped && rollers > 0 && turning) {
            gripRollS += dt;
            if (gripRollS >= 0.2) {
                gripped = false;
                atNip = true;
            }
        }
        if (t < gripStepUntil) {
            rollerAmps += 0.6;
            targetVel *= 0.85;
        }
        rollerVel = rollerSpinTauS > 0 ? rollerVel + (targetVel - rollerVel) * (1 - Math.exp(-dt / rollerSpinTauS))
                : targetVel;
        // DC-motor current: below its free speed the rotor draws extra current in proportion to the speed deficit
        // (back-EMF), ~ rollerSpinAmpsPerPower x power from rest (2.5 A at 0.3): the spin-up (gone after ~3 tau) and
        // the motor-curve part of a load
        if (turning && Math.abs(freeVel) > 0 && Math.abs(rollerVel) < Math.abs(freeVel)) {
            rollerAmps += rollerSpinAmpsPerPower * Math.abs(rollers) * (1 - rollerVel / freeVel);
        }
        // a current spike for a few steps after the power went up (spin-up), and sensor noise (seeded)
        if (Math.abs(rollers) > Math.abs(lastRollerCmd) + 1e-9) {
            rollerSpikeSteps = rollerSpikeLen;
        }
        lastRollerCmd = rollers;
        if (rollerSpikeSteps > 0 && Math.abs(rollers) > 0) {
            rollerAmps += rollerSpikeA;
            rollerSpikeSteps--;
        }
        if (Math.abs(rollers) > 0) {
            rollerAmps += rollerAmpsNoise * rng.nextGaussian();
            rollerVelReported = rollerVel * (1 + rollerSpeedNoise * rng.nextGaussian());
        } else {
            rollerVelReported = rollerVel;
        }

        // indexer
        double cmd = o.indexer;
        double sent = idxGuard.update(t, cmd, Double.NaN, idxVel);
        idxSent = sent;
        double free = sent * LR1Config.freeTicksPerS(LR1Config.INDEXER);
        if (realism && sent != 0) {
            free = idxVel + (free - idxVel) * (1 - Math.exp(-dt / idxAccelTauS));   // the motor spins up
        }
        if (sent == 0 && coast) {
            free = idxVel * Math.exp(-dt / idxCoastTauS);   // BRAKE: the indexer and the stack coast to a stop
            if (Math.abs(free) < 1) {
                free = 0;
            }
        }
        double ds = free * dt / cfg.indexerTicksPerMm;
        // a jam: the stack cannot get further forward than idxForwardLimit (encoder ticks)
        boolean jam = false;
        if (Double.isFinite(idxForwardLimit) && ds > 0) {
            double allowed = Math.max(0, (idxForwardLimit - idxTicks) / cfg.indexerTicksPerMm);
            if (ds > allowed) {
                ds = allowed;
                jam = true;
            }
        }
        if (atNip && sent > 0) {
            atNip = false;
            balls.add(0.0);
            edgeStepUntil = t + 0.10;
        }
        boolean kicking = (o.kicker != 0 || (coast && kickerMoving())) && (retracted || ball1OnKicker) && !blockerStuck;
        boolean moved = moveBalls(ds, kicking);
        boolean stalled = (sent > 0 && !balls.isEmpty() && !moved) || (sent == 0 && !moved && !balls.isEmpty());
        if (jam) {
            stalled = ds <= 1e-9;
            free = ds * cfg.indexerTicksPerMm / dt;
        }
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
        if (Math.abs(idxVel) >= 20) {
            lastFeedMoveT = t;
        }
        if (!balls.isEmpty() && balls.get(0) >= topMm() - 1 && kicking) {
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
        // MANUAL geometry: with the blocker closed its pin holds every ball not already past it one pitch below the top
        double pin = ball1OnKicker && !retracted ? topMm() - cfg.ballPitchMm : Double.MAX_VALUE;
        for (int i = 0; i < balls.size(); i++) {
            double s = balls.get(i);
            double lim = s <= pin + 1e-6 ? Math.min(limit, pin) : limit;
            double n = ds >= 0 ? Math.min(s + ds, lim) : Math.max(0, s + ds);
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

    // ---- coast + close checks (review round 1 #9) ----
    static final double BLOCK_STILL_S = 0.30, KICKER_COAST_S = 0.15;
    /** indexer coast time constant (s); small = a hard BRAKE (the encoder shows no motion while the kicker coasts) */
    double idxCoastTauS = 0.04;
    /** the kicker must never run below this fraction of the target (MANUAL's non-stop SHOOT ALL: its hold floor) */
    double kickFloorFrac = 0.9;
    /**
     * realism (DriverMapHarness: on): the indexer encoder is read one loop late and the indexer motor accelerates
     * with a first-order lag ({@link #idxAccelTauS}); the old map's tests run without it
     */
    boolean realism = false;
    double idxAccelTauS = 0.10;
    /** how many loops old the indexer reading is (realism) */
    int idxLagLoops = 1;
    final java.util.ArrayDeque<Double> lagTicks = new java.util.ArrayDeque<>(), lagVel = new java.util.ArrayDeque<>();
    /** model the kicker / indexer coasting after the command goes to 0 (DriverMapHarness: on; the old map's tests: off) */
    boolean coast = false;
    boolean kickerOn = false;
    /** the blocker pin does not move (servo / linkage failure): nothing passes */
    boolean blockerStuck = false;
    /**
     * MANUAL (coach 7 Dec): the top ball rests ON the kicker past the blocker pin - a kicker running at speed launches it
     * even with the blocker closed; the closed pin holds the next ball one pitch lower. The kicker may then run with the
     * blocker closed (no "kicker before the dwell" violation)
     */
    boolean ball1OnKicker = false;
    /**
     * review round 1 (11 Dec), MANUAL hold-to-shoot rules instead of the 0.3 s coast rules: no LOCK on a stack moving
     * >= manualStillTps within manualLockMaxS of the feed stop; no feed within manualOpenDelayS of the UNLOCK
     */
    boolean manualLockRule = false;
    double manualLockMaxS = 0.15, manualStillTps = 45, manualOpenDelayS = 0.12, lastFeedCmdT = -1e9;
    /** review round 2: no LOCK within this of the kicker's last powered step (unless manualLockMaxS has passed) */
    double manualKickerCoastS = 0.10, lastKickerCmdT = -1e9;
    /** the rollers' MotorGuard (default rules) and what it really sent last step */
    final MotorGuard rollerGuard = new MotorGuard();
    double rollerSent = 0;
    /** the rollers cannot turn until then (a stall: the guard trips after 0.3 s, OFF 0.5 s, retry) */
    double rollerStallUntil = -1e9;
    /** a steady extra load on the rollers while they turn (+0.6 A, 60 % speed) */
    boolean rollerLoad = false;
    double rollerLoadSpeed = 0.6, rollerLoadAmps = 0.6;
    /** the real free speed as a share of the motor spec, extra free current (A), spin-up time constant (s; 0 = none) */
    double rollerFreeSpeedFrac = 1.0, rollerFreeAmpsExtra = 0, rollerSpinTauS = 0;
    /** sensor noise (1 sigma: share of the speed, A) and a spin-up current spike (A for N steps); seeded RNG */
    double rollerSpeedNoise = 0, rollerAmpsNoise = 0, rollerSpikeA = 0;
    /** DC-motor spin-up current (A per unit power from rest; 8.3 = 2.5 A at 0.3) */
    double rollerSpinAmpsPerPower = 0;
    int rollerSpikeLen = 2, rollerSpikeSteps = 0;
    double lastRollerCmd = 0, rollerVelReported = 0;
    final java.util.Random rng = new java.util.Random(42);
    /** report the roller current like the robot does: read one loop earlier, under the power before (harness: on) */
    boolean rollerReadLag = false;
    double prevRollerAmps = 0, prevRollerVel = 0, prevRollerSent = 0;
    /** loops between a roller reading and the logic seeing it (with rollerReadLag; 1 = the robot's normal case) */
    int rollerReadLagLoops = 1;
    double simRollerCmd = 0, simRollerCmdSince = Double.NaN, prevRollerCmd = 0, prevRollerReadT = Double.NaN,
            prevRollerSegT0 = Double.NaN;
    double[] prevRollerTaperRd = null;
    /** give the logic the read stamps (round 21; off = the old unstamped inputs) */
    boolean rollerStamps = true;
    final java.util.ArrayDeque<double[]> rollerReadQueue = new java.util.ArrayDeque<>();
    /** the indexer (and the stack) cannot move forward past this encoder count (NaN = no jam) */
    double idxForwardLimit = Double.NaN;
    double kickerOffT = -1e9, lastFeedMoveT = -1e9;

    boolean kickerMoving() {
        return kickerOn || t - kickerOffT < KICKER_COAST_S;
    }

    // ---- shot scoring from the flywheel RPM (review round 1 #9) ----
    /** true = judge each shot from the measured RPM at release (independent of the logic's solver) */
    boolean scoreFromRpm = false;
    /** the CELL the robot should hit (scoreFromRpm) */
    FieldConstants.Pose cellTarget = FieldConstants.cell(FieldConstants.Alliance.RED, FieldConstants.Cell.AUDIENCE);
    /** per shot: RPM at release / RPM the table needs for the ball's real (moving) path - 1, and the side miss (in) */
    final List<Double> rpmErr = new ArrayList<>(), sideMiss = new ArrayList<>();

    /** straight-line ShotTableData (independent of ShotTable), clamped at the ends */
    static double tableRpm(double d) {
        double[] x = org.firstinspires.ftc.teamcode.lr1.logic.ShotTableData.DISTANCE_IN;
        double[] y = org.firstinspires.ftc.teamcode.lr1.logic.ShotTableData.RPM;
        return interp(x, y, d);
    }

    static double tableTof(double d) {
        return interp(org.firstinspires.ftc.teamcode.lr1.logic.ShotTableData.DISTANCE_IN,
                org.firstinspires.ftc.teamcode.lr1.logic.ShotTableData.TIME_OF_FLIGHT_S, d);
    }

    private static double interp(double[] x, double[] y, double d) {
        if (d <= x[0]) {
            return y[0];
        }
        for (int i = 0; i < x.length - 1; i++) {
            if (d <= x[i + 1]) {
                return y[i] + (y[i + 1] - y[i]) * (d - x[i]) / (x[i + 1] - x[i]);
            }
        }
        return y[y.length - 1];
    }

    /** the inverse of the table: the distance that RPM is for, on the branch nearest {@code near} (NaN = none) */
    static double tableDistanceFor(double rpm, double near) {
        double[] x = org.firstinspires.ftc.teamcode.lr1.logic.ShotTableData.DISTANCE_IN;
        double[] y = org.firstinspires.ftc.teamcode.lr1.logic.ShotTableData.RPM;
        double best = Double.NaN;
        for (int i = 0; i < x.length - 1; i++) {
            double lo = Math.min(y[i], y[i + 1]), hi = Math.max(y[i], y[i + 1]);
            if (rpm < lo || rpm > hi || y[i] == y[i + 1]) {
                continue;
            }
            double d = x[i] + (x[i + 1] - x[i]) * (rpm - y[i]) / (y[i + 1] - y[i]);
            if (Double.isNaN(best) || Math.abs(d - near) < Math.abs(best - near)) {
                best = d;
            }
        }
        return best;
    }

    private void score() {
        double ax = x + Math.cos(h) * cfg.turretAxisFwdIn, ay = y + Math.sin(h) * cfg.turretAxisFwdIn;
        double offset = 42.0 / 25.4;                       // table distance = axis distance - 42 mm
        // the launch (relative to the robot) that reaches the CELL from a robot moving at v: iterate the time of flight
        double tof = 0, need = 0;
        for (int i = 0; i < 20; i++) {
            double gx = cellTarget.x - vx * tof - ax, gy = cellTarget.y - vy * tof - ay;
            need = Math.hypot(gx, gy) - offset;
            tof = tableTof(need);
        }
        rpmErr.add(rpm / tableRpm(need) - 1);
        // the ball's real ground path: turret direction x the speed the RPM gives (inverse table) + robot velocity
        double dist = tableDistanceFor(rpm, need);
        if (Double.isNaN(dist)) {
            dist = need;                                   // RPM outside the table: the RPM error says it all
        }
        double t2 = tableTof(dist), dir = h + Math.toRadians(turretDeg);
        double ux = Math.cos(dir) * (dist + offset) / t2 + vx, uy = Math.sin(dir) * (dist + offset) / t2 + vy;
        double n = Math.hypot(ux, uy), cx = cellTarget.x - ax, cy = cellTarget.y - ay;
        sideMiss.add(Math.abs(cx * uy - cy * ux) / n);
    }

    private void fire(TeleOpLogic.Outputs o) {
        fired++;
        lastFeedMoveT = t;
        if (scoreFromRpm) {
            score();
            rpm *= 1 - 0.066;
            return;
        }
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
