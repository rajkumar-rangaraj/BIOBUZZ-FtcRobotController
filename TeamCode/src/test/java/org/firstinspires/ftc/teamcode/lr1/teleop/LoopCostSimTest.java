package org.firstinspires.ftc.teamcode.lr1.teleop;

import static org.junit.Assert.assertTrue;

import org.junit.Test;

import java.util.Locale;

/**
 * 11 Dec (plan task 7, loop time): counts the hub commands the RED / BLUE and MANUAL brains ask for per loop on the
 * SimRobot and prices them with typical REV hub figures (no robot tonight - the prices are assumptions, the COUNTS are
 * what the code does). RED / BLUE: a roller current read also clears the bulk cache ({@code rollers.freshen =
 * hw::refresh}) - a fresh bulk read for the paired speed (round 23), counted here as 2 extra bulk reads (both hubs:
 * the next getter on the other hub re-reads it too). The shooter reads its current every 5th update (Shooter.update).
 */
public class LoopCostSimTest {
    /** assumed cost of one bulk read per hub / one getCurrent (ms) */
    static final double BULK_MS = 2.5, AMPS_MS = 2.5;
    static final int HUBS = 2;

    static final class Cost {
        int loops, roller, indexer, turret;
        double shooterReads;

        void add(TeleOpLogic.Outputs o, boolean shooterOn) {
            loops++;
            roller += o.readRollerAmps && o.rollers != 0 ? 1 : 0;
            indexer += o.readIndexerAmps && o.indexer != 0 ? 1 : 0;
            turret += o.readTurretAmps ? 1 : 0;
            shooterReads += shooterOn ? 0.2 : 0;
        }

        double msPerLoop(boolean freshen) {
            double extraBulk = freshen ? roller * HUBS * BULK_MS : 0;
            return HUBS * BULK_MS + ((roller + indexer + turret + shooterReads) * AMPS_MS + extraBulk) / loops;
        }

        /** the same loops with the roller / indexer / turret currents read only every nth loop (as ShootRig) */
        double msPerLoopEvery(int n) {
            return HUBS * BULK_MS + ((roller + indexer + turret) / (double) n * (AMPS_MS)
                    + roller / (double) n * HUBS * BULK_MS + shooterReads * AMPS_MS) / loops;
        }

        String line(String what, boolean freshen) {
            return String.format(Locale.US, "%-34s loops %4d  per loop: roller %.2f indexer %.2f turret %.2f shooter"
                            + " %.2f  -> ~%.1f ms of hub I/O per loop (%.1f ms of it the roller freshen)", what, loops,
                    roller / (double) loops, indexer / (double) loops, turret / (double) loops, shooterReads / loops,
                    msPerLoop(freshen), freshen ? roller * HUBS * BULK_MS / loops : 0);
        }
    }

    @Test
    public void redBlueVolleyAndIntakeHubCommands() {
        DriverMapHarness s = new DriverMapHarness(FieldConstants.Alliance.RED, true);
        Cost idle = new Cost(), intake = new Cost(), volley = new Cost();
        for (int i = 0; i < 100; i++) {
            idle.add(s.step(), false);
        }
        s.in.rt = 1;
        for (int i = 0; i < 100; i++) {
            intake.add(s.step(), false);
        }
        s.in.rt = 0;
        s.run(0.5);
        s.preload(4);
        s.tap("x");
        s.tap("rb");
        for (int i = 0; i < 600 && s.logic.volley(); i++) {
            volley.add(s.step(), true);
        }
        assertTrue("the volley fired", s.sim.fired == 4);
        System.out.println(idle.line("RED idle (aim off)", true));
        System.out.println(intake.line("RED RT intake", true));
        System.out.println(volley.line("RED SHOOT ALL volley (4 balls)", true));
        System.out.println(String.format(Locale.US, "RED volley with currents every 5th loop (proposal): ~%.1f ms",
                volley.msPerLoopEvery(5)));
        assertTrue(volley.loops > 0 && volley.roller > 0);
    }

    @Test
    public void manualHoldToShootHubCommands() {
        TeleOpConfig cfg = new TeleOpConfig();
        SimRobot sim = new SimRobot(cfg);
        sim.coast = true;
        sim.realism = true;
        sim.ball1OnKicker = true;
        ManualLogic m = new ManualLogic(cfg);
        TeleOpLogic.Inputs in = new TeleOpLogic.Inputs();
        Cost hold = new Cost();
        sim.balls.clear();
        for (int i = 0; i < 4; i++) {
            sim.balls.add(sim.topMm() - i * cfg.ballPitchMm);
        }
        in.x = false;
        for (int i = 0; i < 150; i++) {
            sim.inputs(in);
            in.x = i == 1;                                   // X pressed after the first (INIT) loop
            TeleOpLogic.Outputs o = m.update(in, Double.NaN);
            sim.step(o, o.shooterRpm);
        }
        in.rb = true;
        for (int i = 0; i < 100; i++) {
            sim.inputs(in);
            TeleOpLogic.Outputs o = m.update(in, Double.NaN);
            hold.add(o, true);
            sim.step(o, o.shooterRpm);
        }
        System.out.println(hold.line("MANUAL hold-to-shoot (no freshen)", false) + "  fired " + sim.fired);
        assertTrue(sim.fired == 4);
    }
}
