package org.firstinspires.ftc.teamcode.lr1.teleop;

import org.firstinspires.ftc.teamcode.lr1.logic.ShotTable;
import org.firstinspires.ftc.teamcode.lr1.logic.TurretGuard;

import java.util.function.Consumer;

/** drives DriverMapLogic against a SimRobot (the TeleOpLogic sim), one 20 ms loop per {@link #step} */
class DriverMapHarness {
    final TeleOpConfig cfg;
    final SimRobot sim;
    final DriverMapLogic logic;
    final FieldConstants.Alliance alliance;
    final TeleOpLogic.Inputs in = new TeleOpLogic.Inputs();
    TeleOpLogic.Outputs out;
    /** runs after the sim filled the inputs (faults the sim has no model for) */
    Consumer<TeleOpLogic.Inputs> extra = i -> { };
    /** runs after the logic, before the sim step (e.g. a loop stall: change sim.dt for this step) */
    Consumer<TeleOpLogic.Outputs> beforeSim = o -> { };
    int poseResets = 0, clears = 0, turretClears = 0, opened = 0;
    final java.util.List<String> gateLog = new java.util.ArrayList<>();
    private boolean wasOpen = false;
    private DriverMapLogic.Gate lastGate = DriverMapLogic.Gate.CLOSED;

    /** 13 Dec: back to the SHIPPED (physical) LOAD RANGE 90..270 - unreachable inside -90..+90 (FrontLoad) */
    DriverMapHarness shippedLoadRange() {
        cfg.loadCenterDeg = org.firstinspires.ftc.teamcode.lr1.hw.LR1Config.TURRET_LOAD_CENTER_DEG;
        cfg.loadHalfDeg = org.firstinspires.ftc.teamcode.lr1.hw.LR1Config.TURRET_LOAD_HALF_DEG;
        return this;
    }

    DriverMapHarness(FieldConstants.Alliance alliance, boolean warmUp) {
        this(alliance, warmUp, true);
    }

    /** calibrated = the pit calibration ("LR1 Roller Calibrate", rollers EMPTY) was run on this sim before the match */
    DriverMapHarness(FieldConstants.Alliance alliance, boolean warmUp, boolean calibrated) {
        this.cfg = FrontLoad.cfg();                         // 13 Dec: the hand-off at the front (FrontLoad)
        this.alliance = alliance;
        this.sim = new SimRobot(cfg);
        FieldConstants.Pose s = FieldConstants.start(alliance);
        sim.x = s.x;
        sim.y = s.y;
        sim.h = s.headingRad;
        this.logic = new DriverMapLogic(alliance, cfg, ShotTable.lr1());
        sim.scoreFromRpm = true;
        sim.coast = true;
        sim.realism = true;
        sim.rollerReadLag = true;
        sim.rollerFreeSpeedFrac = 0.87;                    // a real roller: slower than the spec, spins up
        sim.rollerSpinTauS = 0.05;
        sim.rollerSpeedNoise = 0.03;                       // sensor noise
        sim.rollerAmpsNoise = 0.05;
        sim.rollerSpinAmpsPerPower = 8.3;                  // DC-motor spin-up current (2.5 A from rest at 0.3)
        if (calibrated) {
            recalibrate();
        }
        if (warmUp) {
            step();
        }
    }

    /** -1 = a roller encoder reversed during the calibration (round 21 #3) */
    double calibrationVelSign = 1;

    /** the pit calibration on the sim as it is now (after a roller change in a test: run it again, like the coach) */
    void recalibrate() {
        logic.setRollerCalibration(calibrate());
    }

    /** "LR1 Roller Calibrate" on the sim: rollers EMPTY, from rest, each power 2 s through the same measuring code */
    org.firstinspires.ftc.teamcode.lr1.logic.RollerCalibration calibrate() {
        java.util.List<org.firstinspires.ftc.teamcode.lr1.logic.RollerCalibration.Entry> list = new java.util.ArrayList<>();
        TeleOpLogic.Outputs o = new TeleOpLogic.Outputs();
        TeleOpLogic.Inputs ci = new TeleOpLogic.Inputs();
        o.readRollerAmps = true;
        for (double p : new double[]{cfg.feedRollerPower, logic.rollerInPower}) {
            o.rollers = 0;
            for (int i = 0; i < Math.round(1.5 / sim.dt); i++) {
                sim.step(o, 0);
            }
            o.rollers = p;
            org.firstinspires.ftc.teamcode.lr1.logic.RollerCalibration.Run run =
                    new org.firstinspires.ftc.teamcode.lr1.logic.RollerCalibration.Run(p);
            double t0 = sim.t;
            for (int i = 0; i < Math.round(2.0 / sim.dt); i++) {
                sim.step(o, 0);
                sim.inputs(ci);
                if (ci.rollerAmpsPower > 0) {
                    // like LR1RollerCalibrate: the age from the read / command stamps; the speed signed
                    double age = Double.isFinite(ci.rollerAmpsSegT0) ? ci.rollerAmpsT - ci.rollerAmpsSegT0 : sim.t - t0;
                    run.add(age, ci.rollerAmps, ci.rollerSampleVel * calibrationVelSign);
                    if (ci.rollerTaper) {
                        run.noteTaper();
                    }
                }
            }
            list.add(run.result());
        }
        o.rollers = 0;
        for (int i = 0; i < Math.round(1.5 / sim.dt); i++) {
            sim.step(o, 0);
        }
        return new org.firstinspires.ftc.teamcode.lr1.logic.RollerCalibration(0, list);
    }

    DriverMapHarness() {
        this(FieldConstants.Alliance.RED, true);
    }

    TeleOpLogic.Outputs step() {
        sim.inputs(in);
        extra.accept(in);
        out = logic.update(in);
        if (out.resetPoseToStart) {
            poseResets++;
            FieldConstants.Pose s = FieldConstants.start(alliance);
            sim.x = s.x;
            sim.y = s.y;
            sim.h = s.headingRad;
        }
        if (out.clearFaults) {
            clears++;
            sim.idxGuard.clearJam();                         // as the OpMode: only a latched JAM
            sim.rollerGuard.clearJam();
        }
        if (out.clearTurretFault) {
            turretClears++;
            sim.turretFault = TurretGuard.Fault.NONE;
        }
        if (logic.gate() != lastGate) {
            lastGate = logic.gate();
            gateLog.add(String.format(java.util.Locale.US, "%.2f %s", sim.t, lastGate));
        }
        boolean open = logic.gate() == DriverMapLogic.Gate.OPEN;
        if (open && !wasOpen) {
            opened++;
        }
        wasOpen = open;
        sim.cellTarget = FieldConstants.cell(alliance, logic.cell());
        beforeSim.accept(out);
        sim.step(out, out.shooterRpm);
        return out;
    }

    void run(double seconds) {
        int n = (int) Math.round(seconds / sim.dt);
        for (int i = 0; i < n; i++) {
            step();
        }
    }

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

    /** n balls already stored in the stack (top one at the kicker) */
    void preload(int n) {
        sim.balls.clear();
        for (int i = 0; i < n; i++) {
            sim.balls.add(sim.topMm() - i * cfg.ballPitchMm);
        }
    }

    void tap(String button) {
        set(button, true);
        step();
        set(button, false);
        step();
    }

    /**
     * 7 Dec review: RB pressed with LB held is a STORE press (no volley) even with aim on; LB is let go after this one
     * loop, so the next loop stores (RB still held). Used where a test needs RB storage while aimed.
     */
    void storePress() {
        in.lb = true;
        in.rb = true;
        step();
        in.lb = false;
    }

    void set(String button, boolean v) {
        switch (button) {
            case "a": in.a = v; break;
            case "b": in.b = v; break;
            case "x": in.x = v; break;
            case "y": in.y = v; break;
            case "lb": in.lb = v; break;
            case "rb": in.rb = v; break;
            case "up": in.up = v; break;
            case "down": in.down = v; break;
            case "left": in.left = v; break;
            case "right": in.right = v; break;
            case "back": in.back = v; break;
            case "start": in.start = v; break;
            case "l3": in.l3 = v; break;
            case "r3": in.r3 = v; break;
            default: throw new IllegalArgumentException(button);
        }
    }

    boolean warning(String part) {
        for (String w : out.warnings) {
            if (w.contains(part)) {
                return true;
            }
        }
        return false;
    }

    /** aim mode on, wait until the blocker is open (false = it did not open in maxS) */
    boolean aimAndOpen(double maxS) {
        tap("x");
        return runUntil(maxS, () -> logic.gate() == DriverMapLogic.Gate.OPEN);
    }

    /** shoot the (empty) robot empty: aim, open, RB until the logic says "empty", then B and wait for BLOCK */
    void shootEmpty() {
        sim.balls.clear();
        // round 18: STACK EMPTY clears "maybe loaded" only once the rollers have a CONFIRMED level (two clean
        // gentle pulls) - a cold robot needs a few volleys (each opening = one gentle pull)
        for (int k = 0; k < 6 && logic.stackMaybeLoaded(); k++) {
            if (!aimAndOpen(5)) {
                throw new AssertionError("blocker did not open " + gateLog);
            }
            in.rb = true;
            runUntil(5, () -> logic.gate() != DriverMapLogic.Gate.OPEN);
            in.rb = false;
            tap("b");
            run(1.0);
        }
        if (logic.stackMaybeLoaded()) {
            throw new AssertionError("no EMPTY " + gateLog);
        }
        run(0.5);
    }

    /** two clean RT pulls (no ball at the intake) so the rollers have a CONFIRMED level at the RT power */
    void learnRtLevel() {
        for (int k = 0; k < 3 && !logic.rollerLevelConfirmed(logic.rollerInPower); k++) {
            in.rt = 1;
            run(0.5);
            in.rt = 0;
            run(0.3);
        }
        if (!logic.rollerLevelConfirmed(logic.rollerInPower)) {
            throw new AssertionError("RT roller level not confirmed");
        }
    }

    /** every shot so far scored: RPM within the table's +-2 % window and within 2.5 in sideways */
    String badShots() {
        StringBuilder b = new StringBuilder();
        for (int i = 0; i < sim.rpmErr.size(); i++) {
            if (Math.abs(sim.rpmErr.get(i)) > 0.02 || sim.sideMiss.get(i) > 2.5) {
                b.append(String.format(java.util.Locale.US, " shot %d: rpm %+.1f %% side %.1f in;", i,
                        sim.rpmErr.get(i) * 100, sim.sideMiss.get(i)));
            }
        }
        return b.toString();
    }
}
