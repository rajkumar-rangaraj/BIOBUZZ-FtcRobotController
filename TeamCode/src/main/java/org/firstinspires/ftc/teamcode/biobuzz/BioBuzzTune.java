package org.firstinspires.ftc.teamcode.biobuzz;

import static org.firstinspires.ftc.teamcode.biobuzz.BioBuzzConstants.*;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

/*
 * BioBuzz Tune - tune AIM and WINDMILL FEED on the robot, no code change. SHARE saves; TeleOp and AUTO use the values.
 *
 *   Sticks, LB                 drive (LB = slow)
 *   Square / X (hold)          aim at our CELL (+ drive to the SHOT SPOT distance if one is saved)
 *   Triangle / Y               flywheel ON / OFF (SHOT SPOT speed, or NEAR)
 *   R1 / RB (hold)             FIRE with the values below          Triggers: intake in / out
 *   Circle / B (hold)          unjam (windmill backwards)
 *   D-pad LEFT / RIGHT         AIM TRIM: shots go more LEFT / RIGHT (0.5 deg per press)
 *   LB + D-pad LEFT / RIGHT    EMPTY WAIT -/+ 0.05 s: after a pocket that launched nothing, the next one turns after
 *                              this instead of the pause (shorter = faster, but more often right behind a late ball)
 *   D-pad UP / DOWN            PAUSE between pockets +/- 0.1 s
 *   LB + D-pad UP / DOWN       WINDMILL POWER +/- 0.05
 *   Cross / A                  reset the ball counter
 *   SHARE / Back               SAVE trim, power, pause and empty wait on the robot
 */
@Disabled // 11 Dec OpMode cleanup: old v1 (BIOBUZZ) robot code, not LR1
@TeleOp(name = "BioBuzz Tune", group = "BioBuzz Test")
public class BioBuzzTune extends OpMode {

    private BioBuzzRobot robot;
    private HiveVision vision;
    private TeleOpSettings settings;
    private ShotFeeder feeder;
    private double trim, power, pause, emptyWait;
    private boolean launcherOn = false;
    private int pockets = 0, jams = 0;
    private int feederShotsSeen = 0;
    private final BallCounter ballCounter = BallCounter.forTuning();
    private String note = "";
    private final ElapsedTime noteTimer = new ElapsedTime();
    private final ElapsedTime clock = new ElapsedTime();

    @Override
    public void init() {
        robot = new BioBuzzRobot(hardwareMap);
        settings = TeleOpSettings.load();
        trim = settings.aimTrimDeg;
        power = settings.feedPower;
        pause = settings.feedPauseSec;
        emptyWait = settings.feedEmptyWaitSec;
        try {
            vision = new HiveVision(hardwareMap);
        } catch (Exception e) {
            vision = null;
        }
        rebuildFeeder();
    }

    @Override
    public void init_loop() {
        telemetry.addData("Alliance", "%s (from the last TeleOp / AUTO)", settings.alliance);
        telemetry.addData("Saved", "trim %+.1f deg, power %.2f, pause %.2f s, empty wait %.2f s", trim, power, pause,
                emptyWait);
        telemetry.addData("Camera", vision == null ? "NOT FOUND" : "ok");
    }

    private void rebuildFeeder() {
        settings.feedPower = power;
        settings.feedPauseSec = pause;
        settings.feedEmptyWaitSec = emptyWait;
        feeder = ShotFeeder.fromSettings(settings).skipEmptyPockets(SHOT_SKIP_EMPTY_PAUSE, emptyWait);
        feederShotsSeen = 0;
        if (vision != null) {
            vision.setAimTrimDeg(trim);
        }
    }

    private double speed() {
        return settings.hasSpot() ? settings.spotSpeed : LAUNCHER_NEAR_VELOCITY;
    }

    private void say(String s) {
        note = s;
        noteTimer.reset();
    }

    @Override
    public void loop() {
        if (vision != null) {
            vision.update();
        }
        HiveVision.Target target = vision == null ? null : vision.target(settings.alliance, null);

        // ---------------- Settings ----------------
        boolean changed = false;
        if (gamepad1.dpadLeftWasPressed()) {
            if (gamepad1.left_bumper) {
                emptyWait = Range.clip(round2(emptyWait - 0.05), TeleOpSettings.FEED_EMPTY_WAIT_MIN,
                        TeleOpSettings.FEED_EMPTY_WAIT_MAX);
            } else {
                trim = Range.clip(trim + 0.5, -TeleOpSettings.AIM_TRIM_MAX_DEG, TeleOpSettings.AIM_TRIM_MAX_DEG);
            }
            changed = true;
        } else if (gamepad1.dpadRightWasPressed()) {
            if (gamepad1.left_bumper) {
                emptyWait = Range.clip(round2(emptyWait + 0.05), TeleOpSettings.FEED_EMPTY_WAIT_MIN,
                        TeleOpSettings.FEED_EMPTY_WAIT_MAX);
            } else {
                trim = Range.clip(trim - 0.5, -TeleOpSettings.AIM_TRIM_MAX_DEG, TeleOpSettings.AIM_TRIM_MAX_DEG);
            }
            changed = true;
        } else if (gamepad1.dpadUpWasPressed()) {
            if (gamepad1.left_bumper) {
                power = Range.clip(round2(power + 0.05), TeleOpSettings.FEED_POWER_MIN, TeleOpSettings.FEED_POWER_MAX);
            } else {
                pause = Range.clip(round2(pause + 0.1), TeleOpSettings.FEED_PAUSE_MIN, TeleOpSettings.FEED_PAUSE_MAX);
            }
            changed = true;
        } else if (gamepad1.dpadDownWasPressed()) {
            if (gamepad1.left_bumper) {
                power = Range.clip(round2(power - 0.05), TeleOpSettings.FEED_POWER_MIN, TeleOpSettings.FEED_POWER_MAX);
            } else {
                pause = Range.clip(round2(pause - 0.1), TeleOpSettings.FEED_PAUSE_MIN, TeleOpSettings.FEED_PAUSE_MAX);
            }
            changed = true;
        }
        if (changed) {
            rebuildFeeder();
        }
        if (gamepad1.aWasPressed()) {
            pockets = 0;
            ballCounter.reset();
            jams = 0;
            say("Counter reset");
        }
        if (gamepad1.backWasPressed()) {
            TeleOpSettings saved = TeleOpSettings.load();          // keep alliance + SHOT SPOT as they are on the robot
            saved.aimTrimDeg = trim;
            saved.feedPower = power;
            saved.feedPauseSec = pause;
            saved.feedEmptyWaitSec = emptyWait;
            boolean ok = saved.trySave();
            say(ok ? String.format("SAVED: trim %+.1f, power %.2f, pause %.2f, empty wait %.2f", trim, power, pause,
                    emptyWait) : "SAVE FAILED");
            gamepad1.rumble(ok ? 600 : 200);
        }

        // ---------------- Launcher ----------------
        if (gamepad1.yWasPressed()) {
            launcherOn = !launcherOn;
        }
        boolean fire = gamepad1.right_bumper;
        robot.setLauncherVelocity(launcherOn || fire ? speed() : 0);
        boolean ready = robot.updateLauncherReady();            // one fresh decision per loop

        // ---------------- Drive + aim ----------------
        double scale = gamepad1.left_bumper ? SLOW_DRIVE_SCALE : 1.0;
        double forward = -gamepad1.left_stick_y * scale;
        double strafe = gamepad1.left_stick_x * scale;
        double turn = gamepad1.right_stick_x * scale;
        boolean onTarget = false;
        if (gamepad1.x && target != null) {
            turn = HiveVision.aimTurnCw(target.bearingDeg);
            double toSpot = 0;
            // only to the CELL the spot was saved to (or its twin on the other alliance): not the far CELL behind it
            if (settings.spotIsFor(target.cell) && Math.abs(gamepad1.left_stick_y) < 0.1) {
                toSpot = MotionController.spotForward(target.horizontalIn(), settings.spotRangeIn);
                forward = toSpot;
            }
            onTarget = turn == 0 && toSpot == 0;
        }
        robot.drive(forward, strafe, turn, 1.0);

        // ---------------- Windmill ----------------
        double intake = gamepad1.right_trigger - gamepad1.left_trigger;
        if (gamepad1.b) {
            feeder.reset();
            robot.setIndexerPower(-INDEXER_UNJAM_POWER);
        } else {
            robot.setIndexerPower(feeder.update(clock.seconds(), robot.indexerTicks(), ready, fire));
            String ev = feeder.event();
            if (ev != null && ev.startsWith("JAM ")) {
                jams++;
            }
        }
        if (feeder.shots() != feederShotsSeen) {
            pockets += feeder.shots() - feederShotsSeen;
            feederShotsSeen = feeder.shots();
        }
        if (fire) {
            intake = Math.max(intake, 0) + FEED_INTAKE_BOOST;
        }
        robot.setIntake(intake);
        double vel = robot.launcherVelocity();
        ballCounter.update(clock.seconds(), feeder.feeding(), robot.isLauncherOn() ? speed() : 0, vel);

        // ---------------- Screen ----------------
        telemetry.addData("AIM TRIM", "%+.1f deg   (D-pad LEFT = shots more left, RIGHT = more right, seen from behind the launcher)", trim);
        telemetry.addData("PAUSE", "%.2f s between pockets   (D-pad UP / DOWN)", pause);
        telemetry.addData("EMPTY WAIT", "%.2f s after a pocket that launched nothing%s   (LB + D-pad LEFT / RIGHT)",
                emptyWait, emptyWait >= pause ? " = OFF (not below the pause)" : "");
        telemetry.addData("WINDMILL", "power %.2f   (LB + D-pad UP / DOWN)", power);
        telemetry.addData("Balls / pockets", "%d / %d  = %s   jams %d   (A resets)", ballCounter.balls(), pockets,
                pockets == 0 ? "-" : String.format("%.0f%%", 100.0 * ballCounter.balls() / pockets), jams);
        telemetry.addData("Launcher", "%s %.0f / %.0f t/s %s", robot.isLauncherOn() ? "ON" : "OFF (Y)", vel, speed(),
                ready ? "READY" : "");
        if (target != null) {
            telemetry.addData("CELL", "%s %d tags  camera %.1f  aim %.1f deg  floor %.0f in%s", target.cell,
                    target.tagCount, target.rawBearingDeg, target.bearingDeg, target.horizontalIn(),
                    onTarget ? "  ** ON TARGET **" : "");
        } else {
            telemetry.addData("CELL", vision == null ? "camera missing" : "no " + settings.alliance + " CELL in view");
        }
        telemetry.addData("Windmill", "%s", gamepad1.b ? "UNJAM" : feeder.state().toString());
        if (noteTimer.seconds() < 4 && !note.isEmpty()) {
            telemetry.addData("Note", note);
        }
        telemetry.addData("Saved?", "SHARE saves trim, power and pause");
    }

    private static double round2(double v) {
        return Math.round(v * 100) / 100.0;
    }

    @Override
    public void stop() {
        robot.stopAll();
        if (vision != null) {
            vision.close();
        }
    }
}
