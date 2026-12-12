package org.firstinspires.ftc.teamcode.lr1.teleop;

/**
 * 13 Dec (HOME = FRONT): the TeleOp flow tests (store, SHOOT ALL, sims) run with the turret LOAD RANGE moved to the
 * front half (-90..+90) - what the logic does IF the coach approves a front hand-off. The SHIPPED value stays the
 * physical 90..270 (LR1Config.TURRET_LOAD_CENTER_DEG, an open question): LoadRangeHomeFrontTest pins what the robot
 * does with it.
 */
final class FrontLoad {
    private FrontLoad() {
    }

    static final double CENTER_DEG = 0.0, HALF_DEG = 90.0;

    static TeleOpConfig apply(TeleOpConfig c) {
        c.loadCenterDeg = CENTER_DEG;
        c.loadHalfDeg = HALF_DEG;
        return c;
    }

    static TeleOpConfig cfg() {
        return apply(new TeleOpConfig());
    }
}
