package org.firstinspires.ftc.teamcode.lr1.bench;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;
import org.firstinspires.ftc.teamcode.lr1.hw.LR1Hardware;

/**
 * FOUR FROM ONE SPOT (11 Dec): http://192.168.43.1:8080/dash -> Configuration -> FourShotWeb. Run it from the DRIVER
 * HUB. The robot does not drive or aim: put it on the spot and point it at the CELL first.
 * <p>
 * Load 4 balls. HOLD RB (EACH_BALL false, the default) = BURST: kicker spins up, gate unlocks and stays open while RB
 * is held, indexer and kicker at full power push all 4 straight through. EACH_BALL true = ONE PER GATE OPENING: kicker spins up (KICKER_LEAD_S), gate unlocks, indexer
 * pushes; the flywheel dips (the ball left) = gate LOCKS at once, kicker turns KICK_TAIL_S more, the indexer packs the
 * stack on the gate; when the flywheel is AT SPEED again (and MIN_GAP_S passed) the next ball. After BALLS balls it
 * stops; release RB at any time = gate locks. EACH_BALL false = gate open + non-stop feed while RB is held.
 * D-PAD (gamepad1) up / down = RPM +-25, right / left = +-5. LT + D-PAD (or gamepad2 D-PAD) marks the last ball
 * HIGH (up) / IN (right) / LOW (down) / SIDE (left) in the log. LB = stop a volley, X = clear JAM.
 */
@Config("FourShotWeb")
@TeleOp(name = "LR1 Four Shot (web)", group = "LR1 Bench")
public class LR1BenchFourShotWeb extends LinearOpMode {
    /** flywheel target */
    public static double RPM = 2600;
    public static double COLLECTOR_POWER = 0.8;
    /** indexer while the gate is LOCKED (pushes the stack against the gate) */
    public static double INDEXER_HOLD_POWER = 0.4;
    /** indexer while the gate is OPEN */
    public static double INDEXER_FEED_POWER = 0.9;   // as the single RB shots (one ball per gate opening); burst: 1.0
    public static double KICKER_POWER = 1.0;
    /** RB: kicker spins up this long (s) with the gate LOCKED before it drops (0 = all at once) */
    public static double KICKER_LEAD_S = ShootRig.KICKER_LEAD_S;
    /** true = one ball per gate opening while RB is held: kicker spins up, gate opens, ball goes, gate LOCKS at once,
     *  the stack packs on the gate, flywheel back AT SPEED, next ball (false = gate open + non-stop feed) */
    public static boolean EACH_BALL = true;   // 11 Dec: the burst left ball 4 at 64 % speed; spaced = same speed each
    /** stop after this many balls per RB hold (0 = no limit) */
    public static int BALLS = 4;
    /** flywheel this far below the target = the ball has left */
    public static double SHOT_DROP_RPM = 150;
    /** after each ball the kicker keeps turning this long (s), so the leaving ball is not dragged */
    public static double KICK_TAIL_S = 0.15;
    /** at least this long from one ball to the next gate opening (s), and the flywheel AT SPEED */
    public static double MIN_GAP_S = 0.3;
    /** 0 = next ball only when the flywheel is AT SPEED; e.g. 100 = next ball once it is back within 100 RPM of the
     *  target (faster volley, later balls a little slower: aim ball 1 at the top of the hive) */
    public static double NEXT_BELOW_RPM = 0;
    /** kicker BACKWARDS at this power whenever it is not feeding and the gate is locked (0 = stopped; try 0.15) */
    public static double KICKER_IDLE_POWER = 0;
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
        WebCfg cfg = new WebCfg("FourShotWeb");
        ShootRig rig = null;
        try {
            while (opModeInInit()) {
                tm.addLine("FOUR SHOT - point the robot at the CELL, load 4. After START the flywheel, collector and indexer run. Hands clear.");
                tm.addLine("HOLD RB = gate open, balls one at a time at speed; release = lock.  D-PAD = RPM.  LT + D-PAD = mark.  LB stop, X clear JAM");
                tm.addData("RPM", "%.0f   RUN %s", cfg.num("RPM", RPM), cfg.bool("RUN", RUN));
                tm.addData("Not configured", hw.missingText());
                tm.addData("Battery", "%.2f V", hw.volts());
                tm.update();
            }
            if (isStopRequested()) {
                return;
            }
            rig = new ShootRig(hw, cfg);          // FIRE / ABORT counters start from the values saved now
            rig.log("fourshot");
            ElapsedTime clock = new ElapsedTime();
            rig.start(clock.seconds());
            double volts = hw.volts();
            int loop = 0, lastPad = 0, lastMarkPad = 0;
            double dashRpm = cfg.num("RPM", RPM), padRpm = dashRpm;
            while (opModeIsActive()) {
                boolean readOk = hw.refreshBulk() || hw.bulkOk(hw.indexer);
                double t = clock.seconds();
                if (loop++ % 10 == 0) {
                    volts = hw.volts();
                }
                double cfgRpm = cfg.num("RPM", RPM);
                if (cfgRpm != dashRpm) {                  // a new dashboard value replaces the D-pad value
                    dashRpm = cfgRpm;
                    padRpm = cfgRpm;
                }
                boolean lt = gamepad1.left_trigger > 0.5;
                int markPad = LR1BenchShotTableWeb.markCode(gamepad2.dpad_up || lt && gamepad1.dpad_up,
                        gamepad2.dpad_down || lt && gamepad1.dpad_down, gamepad2.dpad_right || lt && gamepad1.dpad_right,
                        gamepad2.dpad_left || lt && gamepad1.dpad_left);
                if (markPad != 0 && lastMarkPad == 0) {
                    rig.mark(LR1BenchShotTableWeb.MARKS[markPad]);
                }
                lastMarkPad = markPad;
                int pad = lt ? 0 : LR1BenchShotTableWeb.padStep(gamepad1.dpad_up, gamepad1.dpad_down,
                        gamepad1.dpad_right, gamepad1.dpad_left);
                if (pad != 0 && lastPad == 0) {
                    padRpm = Math.max(0, Math.min(LR1Config.SHOOTER_MAX_RPM, padRpm + pad));
                }
                lastPad = pad;
                rig.update(t, volts, padRpm, readOk, gamepad1.right_bumper || gamepad2.right_bumper,
                        gamepad1.left_bumper || gamepad2.left_bumper, gamepad1.x || gamepad2.x);
                if (loop % 4 == 0) {
                    rig.telemetry(tm);
                    tm.addData("RPM SET", "%.0f  (D-pad up/down +-25, right/left +-5)", padRpm);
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
