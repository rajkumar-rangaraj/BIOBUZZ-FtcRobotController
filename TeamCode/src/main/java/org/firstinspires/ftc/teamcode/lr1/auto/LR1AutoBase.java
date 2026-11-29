package org.firstinspires.ftc.teamcode.lr1.auto;

import static com.pedropathing.api.Paths.line;

import com.pedropathing.follower.Follower;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.auto.AutoField;
import org.firstinspires.ftc.teamcode.lr1.hw.CsvLog;
import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;
import org.firstinspires.ftc.teamcode.lr1.hw.LR1Hardware;
import org.firstinspires.ftc.teamcode.lr1.logic.BlockerSequence;
import org.firstinspires.ftc.teamcode.lr1.logic.ShotTable;
import org.firstinspires.ftc.teamcode.lr1.logic.TurretMath;
import org.firstinspires.ftc.teamcode.lr1.pedro.LR1PedroConstants;
import org.firstinspires.ftc.teamcode.lr1.subsystems.ProtectedMotor;
import org.firstinspires.ftc.teamcode.lr1.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.lr1.subsystems.Turret;

/**
 * LR1 AUTO skeleton: start at the BIOBUZZ CELL-wall start, spin up + aim the turret at the CELL, fire the preloads with
 * the v12.1 blocker sequence, park in slot A. It compiles and is safe, but it is NOT match-ready:
 * <ul>
 *   <li>TODO(hardware) start / shot / park poses are the BIOBUZZ placeholders (AutoField, 18 in robot) - measure LR1;</li>
 *   <li>TODO(hardware) CELL aim point and the shot table (LR1Config.SHOT_*) - TEST_PLAN S0 / S2;</li>
 *   <li>TODO(hardware) Pedro must be tuned first (LR1PedroConstants.FORESIGHT_TUNED); until then it does not drive;</li>
 *   <li>TODO turret loading flow (SOFTWARE_PLAN LOAD RANGE / G407 counting) - only the kicker feeds here;</li>
 *   <li>TODO Plan A (GARDEN, partner preloads, FLOWER, 2 TIPs) from SOFTWARE_PLAN "AUTO".</li>
 * </ul>
 * INIT: turn the turret by hand onto the alignment mark and press X (zero). Without the zero the turret does not move.
 */
public abstract class LR1AutoBase extends LinearOpMode {
    public static final int PRELOADS = 4;                 // SOFTWARE_PLAN AUTO: "fire 4 preloads"
    public static final double SPIN_UP_MAX_S = 3.0;
    public static final double SHOOT_MAX_S = 8.0;
    public static final double PARK_SPEED = 0.6;          // fraction of top speed
    public static final double TURRET_KP = 0.01;          // power per deg, TUNE
    /** TODO(hardware): the CELL opening in the field frame (RED); placeholder = the CELL wall in front of the start */
    public static final AutoField.Pose CELL_AIM = new AutoField.Pose(AutoField.CELL_X, -AutoField.WALL_IN, 0);

    protected abstract AutoField.Alliance alliance();

    private enum Step { SPIN_UP, SHOOT, PARK, DONE }

    private LR1Hardware hw;
    private Follower follower;
    private Turret turret;
    private Shooter shooter;
    private ProtectedMotor indexer;
    private final BlockerSequence blocker = new BlockerSequence();
    private final ShotTable table = ShotTable.lr1();
    private final ElapsedTime clock = new ElapsedTime();
    private double lastRpm = 0, backOffStart = Double.NaN;

    @Override
    public void runOpMode() {
        hw = new LR1Hardware(hardwareMap);
        turret = new Turret(hw.turret);
        shooter = new Shooter(hw.shooter);
        indexer = new ProtectedMotor(LR1Config.INDEXER, hw.indexer);
        String pedroProblem = null;
        try {
            follower = LR1PedroConstants.createFollower(hardwareMap);
        } catch (RuntimeException e) {
            pedroProblem = "Pedro could not start: " + e.getMessage();
        }
        if (pedroProblem == null && !LR1PedroConstants.FORESIGHT_TUNED) {
            pedroProblem = "Pedro NOT TUNED (LR1PedroConstants.FORESIGHT_TUNED): AUTO shoots but does not drive";
        }
        AutoField.Pose start = AutoField.START_CELL_WALL.forAlliance(alliance());
        AutoField.Pose park = AutoField.slot(AutoField.Slot.A).forAlliance(alliance());
        AutoField.Pose aim = CELL_AIM.forAlliance(alliance());
        if (hw.blocker != null) {
            hw.blocker.setPosition(LR1Config.BLOCKER_BLOCK_POS);
        }
        CsvLog log = new CsvLog("auto", "t", "step", "x", "y", "headingDeg", "turretDeg", "rpm", "targetRpm", "blocker",
                "shots");

        while (opModeInInit()) {
            hw.refresh();
            if (gamepad1.xWasPressed()) {
                turret.zeroOnMark();
                gamepad1.rumble(200);
            }
            telemetry.addLine("LR1 AUTO " + alliance() + " (SKELETON - see TODOs)");
            telemetry.addLine("Place: CELL-wall start, facing the audience (BIOBUZZ placeholder pose)");
            telemetry.addData("Turret", turret.zeroed() ? "zeroed on the mark" : "turn it onto the mark, press X");
            if (pedroProblem != null) {
                telemetry.addLine("!! " + pedroProblem);
            }
            telemetry.addData("Not configured", hw.missingText());
            telemetry.addData("Battery", "%.2f V", hw.volts());
            telemetry.update();
        }
        if (isStopRequested()) {
            return;
        }
        clock.reset();
        boolean drive = follower != null && LR1PedroConstants.FORESIGHT_TUNED;
        if (follower != null) {
            follower.setPose(pedro(start));
        }
        Step step = Step.SPIN_UP;
        double stepT = 0;
        while (opModeIsActive()) {
            hw.refresh();
            double t = clock.seconds();
            if (follower != null) {
                follower.update();
            }
            AutoField.Pose here = here(start);
            double dist = Math.hypot(aim.x - here.x, aim.y - here.y);
            double turretTarget = TurretMath.aimDeg(here.x, here.y, Math.toRadians(here.headingDeg), aim.x, aim.y);

            switch (step) {
                case SPIN_UP:
                    shooter.setTargetRpm(table.rpmAt(dist));
                    turret.seek(t, turretTarget, TURRET_KP, false);
                    if (shooter.ready() || t - stepT > SPIN_UP_MAX_S) {
                        blocker.request();
                        step = Step.SHOOT;
                        stepT = t;
                    }
                    break;
                case SHOOT:
                    turret.seek(t, turretTarget, TURRET_KP, false);
                    shoot(t, PRELOADS - blocker.shots());
                    if (blocker.shots() >= PRELOADS || t - stepT > SHOOT_MAX_S
                            || blocker.state() == BlockerSequence.State.FAULT) {
                        blocker.cancel();
                        step = Step.PARK;
                        stepT = t;
                        if (drive) {
                            follower.follow(path(follower.pose(), pedro(park)));
                        }
                    }
                    break;
                case PARK:
                    turret.seek(t, TurretMath.MARK_DEG, TURRET_KP, false);
                    shoot(t, 0);                                   // finishes CLOSING -> BLOCKED
                    shooter.setTargetRpm(0);
                    if (!drive || (t - stepT > 0.3 && !follower.isBusy())) {
                        step = Step.DONE;
                    }
                    break;
                default:
                    turret.stop();
                    shooter.stop();
                    indexer.stop();
                    break;
            }
            if (step != Step.DONE) {
                shooter.update(t, hw.volts());
            }
            log.row(t, step.toString(), here.x, here.y, here.headingDeg, turret.deg(), shooter.rpm(),
                    shooter.targetRpm(), blocker.state().toString(), blocker.shots());
            telemetry.addData("Step", step);
            telemetry.addData("Pose", "%.1f, %.1f in  %.0f deg", here.x, here.y, here.headingDeg);
            telemetry.addData("Shooter", "%.0f / %.0f RPM  ready %s", shooter.rpm(), shooter.targetRpm(), shooter.ready());
            telemetry.addData("Turret", "%.1f deg -> %.1f  %s", turret.deg(), TurretMath.legalTarget(turretTarget),
                    turret.guard().reason());
            telemetry.addData("Blocker", "%s  shots %d  %s", blocker.state(), blocker.shots(), blocker.fault());
            telemetry.update();
        }
        hw.stopAll();
        if (follower != null) {
            follower.stop();
            follower.drivetrain.stop();
        }
        log.close();
    }

    /** one loop of the blocker sequence: servo, kicker and indexer outputs */
    private void shoot(double t, int ballsLeft) {
        double rpm = shooter.rpm();
        double dipLevel = shooter.targetRpm() * (1 - LR1Config.SHOOTER_DIP_FRAC);
        boolean dip = blocker.kicker() && rpm < dipLevel && lastRpm >= dipLevel;
        lastRpm = rpm;
        double idxTicks = indexer.present() ? indexer.ticks() : 0;
        boolean backOffDone = !Double.isNaN(backOffStart)
                && Math.abs(idxTicks - backOffStart) >= LR1Config.INDEXER_BACKOFF_TICKS;
        boolean indexerStill = !indexer.present() || Math.abs(indexer.vel()) < 20;
        blocker.update(t, shooter.ready(), dip, backOffDone || !indexer.present(), !blocker.kicker(), indexerStill,
                ballsLeft);

        if (hw.blocker != null) {
            hw.blocker.setPosition(blocker.retract() ? LR1Config.BLOCKER_RETRACT_POS : LR1Config.BLOCKER_BLOCK_POS);
        }
        if (hw.kicker != null) {
            hw.kicker.setPower(blocker.kicker() ? LR1Config.KICKER_FEED_POWER : 0);
        }
        switch (blocker.indexer()) {
            case BACK_OFF:
                if (Double.isNaN(backOffStart)) {
                    backOffStart = idxTicks;
                }
                indexer.set(t, -LR1Config.INDEXER_BACKOFF_POWER, false);
                break;
            case FEED:
                backOffStart = Double.NaN;
                // the indexer may push a ball into the turret only inside the LOAD RANGE
                indexer.set(t, TurretMath.inLoadRange(turret.deg()) ? LR1Config.INDEX_LOAD_POWER : 0, false);
                break;
            default:
                backOffStart = Double.NaN;
                indexer.set(t, 0, false);
                break;
        }
    }

    private AutoField.Pose here(AutoField.Pose start) {
        if (follower == null) {
            return start;
        }
        com.pedropathing.math.Pose p = follower.pose();
        return new AutoField.Pose(p.x() - 72, p.y() - 72, Math.toDegrees(p.heading()));
    }

    /** field frame (AutoField, origin at the centre) -> Pedro (origin in a corner, inches, radians) */
    private static com.pedropathing.math.Pose pedro(AutoField.Pose p) {
        return new com.pedropathing.math.Pose(p.x + 72, p.y + 72, Math.toRadians(p.headingDeg));
    }

    private static Path path(com.pedropathing.math.Pose from, com.pedropathing.math.Pose to) {
        return line(from, to).linear(from.heading(), to.heading())
                .with(LR1PedroConstants.foresightConfig.maxPathSpeed.at(PARK_SPEED));
    }
}
