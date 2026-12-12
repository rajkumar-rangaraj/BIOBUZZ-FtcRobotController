package org.firstinspires.ftc.teamcode.lr1.teleop;

import org.firstinspires.ftc.teamcode.lr1.logic.ShotTable;

/** drives TeleOpLogic against a SimRobot, one 20 ms loop per {@link #step}; the test sets the gamepad fields */
class SimHarness {
    final TeleOpConfig cfg;
    final SimRobot sim;
    final TeleOpLogic logic;
    final TeleOpLogic.Inputs in = new TeleOpLogic.Inputs();
    TeleOpLogic.Outputs out;
    int rumbles = 0, poseResets = 0, zeroes = 0, turretClears = 0;

    SimHarness(TeleOpConfig cfg, FieldConstants.Alliance alliance) {
        this(cfg, alliance, true);
    }

    /** @param warmUp run one loop with nothing pressed first (false = test buttons held into START) */
    SimHarness(TeleOpConfig cfg, FieldConstants.Alliance alliance, boolean warmUp) {
        this.cfg = FrontLoad.apply(cfg);                    // 13 Dec: the hand-off at the front (FrontLoad)
        this.sim = new SimRobot(cfg);
        this.logic = new TeleOpLogic(alliance, cfg, ShotTable.lr1());
        if (warmUp) {
            step();
        }
    }

    /** 13 Dec: back to the SHIPPED (physical) LOAD RANGE 90..270 - unreachable inside -90..+90 (FrontLoad) */
    SimHarness shippedLoadRange() {
        cfg.loadCenterDeg = org.firstinspires.ftc.teamcode.lr1.hw.LR1Config.TURRET_LOAD_CENTER_DEG;
        cfg.loadHalfDeg = org.firstinspires.ftc.teamcode.lr1.hw.LR1Config.TURRET_LOAD_HALF_DEG;
        return this;
    }

    SimHarness() {
        this(new TeleOpConfig(), FieldConstants.Alliance.RED);
    }

    TeleOpLogic.Outputs step() {
        sim.inputs(in);
        out = logic.update(in);
        if (out.rumbleMs > 0) {
            rumbles++;
        }
        if (out.resetPoseToStart) {
            poseResets++;
            FieldConstants.Pose s = FieldConstants.start(logic.alliance);
            sim.x = s.x;
            sim.y = s.y;
            sim.h = s.headingRad;
        }
        if (out.zeroTurret) {
            zeroes++;
            sim.turretZeroed = true;
            sim.turretZeroTrusted = true;
            sim.turretFault = org.firstinspires.ftc.teamcode.lr1.logic.TurretGuard.Fault.NONE;
        }
        if (out.clearTurretFault) {
            turretClears++;
            sim.turretFault = org.firstinspires.ftc.teamcode.lr1.logic.TurretGuard.Fault.NONE;
        }
        sim.rangeIn = logic.solver.distanceIn;
        sim.step(out, out.shooterRpm);
        return out;
    }

    void run(double seconds) {
        int n = (int) Math.round(seconds / sim.dt);
        for (int i = 0; i < n; i++) {
            step();
        }
    }

    /** run until the condition holds or the time is up; returns whether it held */
    boolean runUntil(double maxS, java.util.function.BooleanSupplier done) {
        int n = (int) Math.round(maxS / sim.dt);
        for (int i = 0; i < n; i++) {
            step();
            if (done.getAsBoolean()) {
                return true;
            }
        }
        return false;
    }

    /** n balls already in the stack (preloads), and the count told to the logic */
    void preload(int n) {
        sim.balls.clear();
        for (int i = 0; i < n; i++) {
            sim.balls.add(sim.topMm() - i * cfg.ballPitchMm);
        }
        logic.intake.setHeld(n);
    }
}
