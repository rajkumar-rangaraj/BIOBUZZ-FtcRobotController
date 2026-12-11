package org.firstinspires.ftc.teamcode.lr1.bench;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.lr1.hw.LR1Hardware;

/**
 * Shooting test from a BROWSER (10 Dec): http://192.168.43.1:8080/dash -> Configuration -> ShootTestWeb. Run it
 * from the DRIVER HUB (INIT, START there - without one the robot stops the OpMode after about 30 s, and its STOP is
 * the emergency stop). The robot does not drive.
 * <p>
 * After START: flywheel at RPM, collector, kicker and indexer (HOLD power) on, drop gate LOCKED. FIRE (raise it by 1
 * and save, or gamepad RB) = one volley: waits for the flywheel at speed, backs the indexer off, unlocks the gate,
 * feeds OPEN_S, stops the feed, stops the kicker, locks again. ABORT (+1, or gamepad LB) stops a volley. CLEAR (+1, or
 * gamepad X) clears an indexer / collector JAM. RUN false = everything off. The indexer pushes the stack onto the
 * locked gate at INDEXER_HOLD_POWER and stops once it is packed (0 = never pushes).
 */
@Config("ShootTestWeb")
@TeleOp(name = "LR1 Shoot Test (web)", group = "LR1 Bench")
public class LR1BenchShootWeb extends LinearOpMode {
    /** flywheel target */
    public static double RPM = 2600;
    public static double COLLECTOR_POWER = 0.8;
    /** indexer while the gate is LOCKED (pushes the stack against the gate) */
    public static double INDEXER_HOLD_POWER = 0.4;
    /** indexer while the gate is OPEN */
    public static double INDEXER_FEED_POWER = 0.9;
    public static double KICKER_POWER = 1.0;
    /** RB: kicker spins up this long (s) with the gate LOCKED before it drops (0 = all at once) */
    public static double KICKER_LEAD_S = ShootRig.KICKER_LEAD_S;
    /** feed time per volley with the gate open (s) */
    public static double OPEN_S = 2.0;
    /** gate turn speed (servo deg/s); 0 = jump (as MANUAL). If the gate does not move, try 60 */
    public static double GATE_SPEED_DEG_S = 0;
    /** true = no drop gate (only if LR83 is broken): gate servo off, kicker always on, indexer only on FIRE. Read at START */
    public static boolean NO_GATE = false;
    /** true = gate unlocked + indexer feeding, as holding RB (false = locks again) */
    public static boolean UNLOCK = false;
    /** NO_GATE only: true = the indexer feeds non-stop whenever the flywheel is at speed (false = only on FIRE / RB) */
    public static boolean FEED = false;
    /** false = flywheel, collector, indexer, kicker off */
    public static boolean RUN = true;
    /** raise by 1 + save = one volley */
    public static int FIRE = 0;
    /** raise by 1 + save = stop the volley */
    public static int ABORT = 0;
    /** raise by 1 + save = clear an indexer / collector JAM */
    public static int CLEAR = 0;

    @Override
    public void runOpMode() {
        Telemetry tm = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        tm.setMsTransmissionInterval(100);
        LR1Hardware hw = new LR1Hardware(hardwareMap);
        WebCfg cfg = new WebCfg("ShootTestWeb");
        ShootRig rig = null;
        try {
            while (opModeInInit()) {
                tm.addLine("SHOOT TEST - after START the flywheel, collector and indexer run; the kicker only while RB / a volley. Hands clear.");
                tm.addLine("HOLD RB (or UNLOCK true) = gate open + feed, release = lock.  FIRE +1 = timed volley.  ABORT: +1 or LB.  CLEAR JAM: +1 or X.  STOP = Driver Hub");
                tm.addData("RPM", "%.0f   RUN %s", cfg.num("RPM", RPM), cfg.bool("RUN", RUN));
                tm.addData("Not configured", hw.missingText());
                tm.addData("Battery", "%.2f V", hw.volts());
                tm.update();
            }
            if (isStopRequested()) {
                return;
            }
            rig = new ShootRig(hw, cfg);          // FIRE / ABORT counters start from the values saved now
            rig.log("shoottest");
            ElapsedTime clock = new ElapsedTime();
            rig.start(clock.seconds());
            double volts = hw.volts();
            int loop = 0;
            while (opModeIsActive()) {
                boolean readOk = hw.refreshBulk() || hw.bulkOk(hw.indexer);
                double t = clock.seconds();
                if (loop++ % 10 == 0) {
                    volts = hw.volts();
                }
                rig.update(t, volts, cfg.num("RPM", RPM), readOk, gamepad1.right_bumper || gamepad2.right_bumper,
                        gamepad1.left_bumper || gamepad2.left_bumper, gamepad1.x || gamepad2.x);
                if (loop % 4 == 0) {
                    rig.telemetry(tm);
                    tm.addData("Battery", "%.1f V", volts);
                    tm.update();
                }
            }
        } finally {
            if (rig != null) {
                rig.shutdown();
            } else {
                hw.stopAll(false);                 // stopped in INIT: the gate was never moved, leave it
            }
        }
    }
}
