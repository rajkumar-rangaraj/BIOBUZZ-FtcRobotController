package org.firstinspires.ftc.teamcode.lr1.teleop;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.lr1.hw.CsvLog;
import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;
import org.firstinspires.ftc.teamcode.lr1.hw.LR1Hardware;
import org.firstinspires.ftc.teamcode.lr1.localization.PoseSession;
import org.firstinspires.ftc.teamcode.lr1.logic.HoldToConfirm;
import org.firstinspires.ftc.teamcode.lr1.logic.ManualFeed;
import org.firstinspires.ftc.teamcode.lr1.logic.TurretMath;
import org.firstinspires.ftc.teamcode.lr1.logic.TurretZeroMemory;
import org.firstinspires.ftc.teamcode.lr1.subsystems.ProtectedMotor;
import org.firstinspires.ftc.teamcode.lr1.subsystems.Shooter;

/**
 * BACKUP TeleOp (4 Dec, team): everything by hand, NO pre-checks - INIT, PLAY, drive. Use it for testing and in a
 * match when the main TeleOp cannot be used (turret not zeroed, Pinpoint / camera / pose problem). The main
 * TeleOp (LR1TeleOpBase) is unchanged.
 * <p>
 * 6 Dec: the COMMON button map (same buttons as LR1 TeleOp RED / BLUE wherever MANUAL has the same job) lives in the
 * pure, unit-tested {@link ManualLogic}; this class only moves values between the hardware and it. One driver on
 * gamepad 1 OR 2 ({@link DriverPad}). Every loop's buttons + outputs go to /sdcard/lr1/manual_*.csv.
 * <p>
 * Kept protections only: the turret jogs ONLY with a zero on the mark (carried from an earlier OpMode by
 * TurretZeroMemory, or INIT HOLD X 1 s with the turret on the FRONT mark - review 13 Dec: no window relative to an
 * unknown INIT position, it could cross the rear arc outside the cable-safe range) and then only inside the soft limits
 * -90..+90 with a 5 deg margin; a turret current cut-off and an encoder watchdog; indexer / roller stall guards; the shooter guard; the blocker never closes on a
 * moving feed. 11 Dec: HOLD RB = shoot (gate opens, feed 0.9 + kicker at speed), release = gate LOCKED at once (as the
 * ShootRig web test of 10 Dec); the kicker runs ONLY while shooting with the gate open.
 */
@TeleOp(name = "LR1 TeleOp MANUAL (backup)", group = "LR1")
public class LR1TeleOpManual extends LinearOpMode {

    private CsvLog log;
    private final BlockerV17 v17 = new BlockerV17();
    private final BlockerV17.Sense v17In = new BlockerV17.Sense();
    private boolean v17LastY = false;
    /** the blocker was commanded RETRACT last (8 Dec bug bash BB04 #4 / BB10 #1) */
    private boolean blockerOpen = false;

    @Override
    public void runOpMode() {
        LR1Hardware hw = new LR1Hardware(hardwareMap);
        try {
            run(hw);
        } finally {
            // as the RED / BLUE shutdown: feed first, every motor off; an OPEN blocker BLOCKs only once the feed is
            // seen still (a crash mid-volley must not close on a coasting ball); the log is closed even on a crash
            boolean interrupted = Thread.interrupted();
            boolean canCommand = !LR1Hardware.dangerousWritesBlocked();
            hw.stopAll(!blockerOpen);
            if (blockerOpen && canCommand) {
                interrupted |= hw.blockWhenFeedStill(0.30, 0.35);
            }
            if (log != null) {
                log.close();
            }
            if (interrupted || Thread.interrupted()) {
                Thread.currentThread().interrupt();
            }
        }
    }

    private static int b(boolean v) {
        return v ? 1 : 0;
    }

    private void run(LR1Hardware hw) {
        hw.driveSpeedControl();                                // 4 Dec: equal wheel speeds (robot curved right)
        TeleOpConfig cfg = new TeleOpConfig();
        Shooter shooter = new Shooter(hw.shooter);
        ProtectedMotor indexer = new ProtectedMotor(LR1Config.INDEXER, hw.indexer);
        indexer.guard.stallPower = LR1Config.INDEXER_STALL_POWER;
        ProtectedMotor rollers = new ProtectedMotor(LR1Config.ROLLERS, hw.rollers);
        ManualLogic logic = new ManualLogic(cfg);
        TeleOpLogic.Inputs in = new TeleOpLogic.Inputs();
        DcMotorEx[] wheels = {hw.fl, hw.fr, hw.bl, hw.br};
        telemetry.setMsTransmissionInterval(100);

        HoldToConfirm zeroHold = new HoldToConfirm(1.0);
        while (opModeInInit()) {
            hw.refresh();
            // review 13 Dec: the turret jogs only with a zero on the FRONT mark (carried, or HOLD X 1 s here)
            double velDegS = hw.turret == null ? Double.NaN : hw.turret.getVelocity() / TurretMath.TICKS_PER_DEG;
            boolean still = Double.isFinite(velDegS) && Math.abs(velDegS) < 5.0;
            // review 13 Dec: the carry rule of PLAY checked every INIT loop; a trusted zero only re-zeros near the mark
            double ticksNow = hw.turret == null ? Double.NaN : hw.turret.getCurrentPosition();
            boolean carryOk = hw.turret != null && TurretZeroMemory.wouldCarry(ticksNow);
            String zeroNo = ManualLogic.zeroRefusal(carryOk, carryOk ? TurretMath.ticksToDeg(ticksNow) : Double.NaN);
            boolean xHeld = gamepad1.x || gamepad2.x;
            if (hw.turret != null && zeroHold.update(getRuntime(), xHeld, still && zeroNo == null)) {
                hw.turret.setPower(0);
                hw.turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
                hw.turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                TurretZeroMemory.zeroed();
                DriverPad.rumble(gamepad1, gamepad2, 300);
            }
            telemetry.addLine("LR1 TeleOp MANUAL (backup) - no checks, everything by hand");
            telemetry.addLine("One driver, gamepad 1 or 2 (now: " + DriverPad.which(gamepad1, gamepad2) + ")");
            telemetry.addLine(ManualLogic.turretInitLine(hw.turret != null && TurretZeroMemory.valid(), carryOk));
            if (xHeld && zeroNo != null) {
                telemetry.addLine("!! X refused: " + zeroNo);
            }
            for (String l : ManualLogic.gamepadDiagram()) {
                telemetry.addLine(l);
            }
            if (LR1Config.BLOCKER_V17) {
                telemetry.addData("Blocker", LR1Config.blockerLine());
            }
            telemetry.addData("Not configured", hw.missingText());
            telemetry.addData("Battery", "%.2f V", hw.volts());
            telemetry.update();
        }
        if (isStopRequested()) {
            return;
        }
        // 8 Dec bug bash (BB02 #9, G403): never move the blocker during INIT (AUTO may have left it limp anywhere) -
        // BLOCK is written right after PLAY
        if (hw.blocker != null) {
            hw.blocker.setPosition(LR1Config.BLOCKER_BLOCK_POS);
        }
        logic.blockerClosedAt(0);                          // review: the close settle counts from this BLOCK write
        PoseSession.consumeAutoCarry();                    // the AUTO pose is this TeleOp's now (as RED / BLUE)

        hw.refresh();
        double turretInit = hw.turret == null ? 0 : hw.turret.getCurrentPosition();
        double ticksPerDeg = LR1Config.TICKS_435 * 2.75 / 360.0;          // goBILDA turret kit 176T / 64T
        // 8 Dec bug bash (BB03 #2): a carried zero (AUTO / an earlier OpMode, encoder unchanged) gives ABSOLUTE limits
        final boolean turretZero = hw.turret != null && TurretZeroMemory.carryOver(turretInit);
        boolean rememberZero = turretZero;
        ElapsedTime clock = new ElapsedTime();
        logic.feed.now = clock::seconds;                    // the close re-checks the still sample's age at the decision
        log = new CsvLog("manual", "t", "lx", "ly", "rx", "LT", "RT", "LB", "RB", "A", "B", "X", "Y",
                "dUp", "dDown", "dLeft", "dRight", "L3", "R3", "start", "back", "flywheel", "rpm", "targetRpm",
                "feed", "indexer", "rollers", "turret", "scoop", "faults", "lastButton", "shooterAmps", "shooterDiag", "headingDeg", "FL", "FR", "BL", "BR");
        double volts = hw.volts(), headingDeg = Double.NaN;
        boolean readTurretAmps = false;
        int loop = 0;

        while (opModeIsActive()) {
            // review 10 Dec: the hubs' bulk reads happen HERE (once per hub), before the optional Pinpoint I2C read;
            // a failed read (zero-filled placeholder) is marked so its zeros never count as readings
            boolean bulkOk = hw.refreshBulk();
            double t = clock.seconds();
            double bulkT = t;                               // when the encoders / velocities were really acquired
            boolean slowRead = loop++ % 10 == 0;
            if (slowRead) {
                volts = hw.volts();
            }
            // log only (8 Dec: "the robot rotates when stopping"): an I2C read, so every 10th loop like the battery;
            // the CSV carries the last value
            if (hw.pinpoint != null && slowRead) {
                try {
                    hw.pinpoint.update(GoBildaPinpointDriver.ReadData.ONLY_UPDATE_HEADING);
                    headingDeg = hw.pinpoint.getHeading(AngleUnit.DEGREES);
                } catch (RuntimeException e) {
                    headingDeg = Double.NaN;                // the backup TeleOp never stops for the Pinpoint
                }
            }

            // ---------- inputs ----------
            in.t = t;
            DriverPad.read(in, gamepad1, gamepad2);
            in.hasShooter = shooter.present();
            in.hasIndexer = indexer.present();
            in.hasRollers = rollers.present();
            in.hasKicker = hw.kicker != null;
            in.hasBlocker = hw.blocker != null;
            in.hasScoop = hw.scoop != null;
            in.hasTurret = hw.turret != null;
            double turretTicks = hw.turret == null ? Double.NaN : hw.turret.getCurrentPosition();
            in.turretZeroed = turretZero;
            in.turretDeg = hw.turret == null ? Double.NaN : turretZero ? TurretMath.ticksToDeg(turretTicks)
                    : (turretTicks - turretInit) / ticksPerDeg;
            in.shooterRpm = shooter.rpm();
            in.shooterFault = shooter.faulted() ? shooter.faultReason() : null;
            in.shooterDiag = shooter.faulted() ? shooter.diagnosis().label : null;
            in.shooterRearmNo = shooter.rearmRefusal(t);
            in.indexerFault = indexer.jammed() ? "INDEXER JAM: " + indexer.guard.lastReason() : null;
            in.idxTicks = indexer.ticks();
            in.idxVel = indexer.vel();
            in.idxT = bulkT;                                // the close's still window and stale-gap check use it
            // review 10 Dec: only the samples of a hub whose read FAILED are invalid (shooter / indexer: their own hub)
            in.idxValid = true;
            if (!bulkOk && !hw.bulkOk(hw.indexer)) {
                in.indexerReadFailed();                     // not still, no travel
            }
            if (!bulkOk && !hw.bulkOk(hw.shooter)) {
                in.shooterReadFailed();                     // never "spun down"
            }
            in.idxSent = indexer.lastOut();                 // what the guard really sent last loop (0 while OFF)
            in.rollerFault = rollers.jammed() ? "ROLLER JAM: " + rollers.guard.lastReason() : null;
            double turretAmps = readTurretAmps ? LR1Hardware.amps(hw.turret) : Double.NaN;

            TeleOpLogic.Outputs out = logic.update(in, turretAmps);
            if (LR1Config.BLOCKER_V17) {                    // v17 blocker rules on top of the brain (flag off: none)
                v17In.t = t;
                v17In.idxTicks = indexer.ticks();
                v17In.idxVel = indexer.vel();
                v17In.idxAmps = indexer.lastAmps();
                v17In.idxAmpsPower = indexer.lastAmpsPower();
                v17In.rpm = shooter.rpm();
                v17In.targetRpm = out.shooterRpm;
                v17In.switchPresent = hw.blockerSwitchPresent();
                v17In.switchPressed = hw.blockerSwitchPressed();
                v17In.yPressed = in.y && !v17LastY;
                v17LastY = in.y;
                v17In.stackEmpty = logic.volleyEnd() != null && logic.volleyEnd().startsWith("STACK EMPTY");
                v17In.closing = logic.feed.state() == org.firstinspires.ftc.teamcode.lr1.logic.ManualFeed.State.CLOSING;
                v17In.volley = logic.volley();
                v17In.rbHeld = in.rb;
                v17.apply(v17In, out);
            }

            if (out.rearmShooter) {
                shooter.resetFault(t);                      // Y only: a latched fault, 3 per run, 5 s after the trip
            }
            if (out.clearFaults) {
                indexer.guard.clearJam();                   // only a latched JAM; a retry pause stays
                rollers.guard.clearJam();
            }

            // ---------- drive ----------
            for (int i = 0; i < 4; i++) {
                LR1Hardware.power(wheels[i], out.drive[i]);
            }

            // ---------- flywheel ----------
            shooter.setTargetRpm(out.shooterRpm);
            shooter.update(t, volts);

            // ---------- review round 1 (11 Dec): an UNLOCK is written FIRST (before any feed power), a LOCK LAST (after
            // the zero feed powers) - the brain also holds the feed 0 for ManualFeed.OPEN_DELAY_S after the unlock ----------
            boolean unlockFirst = hw.blocker != null && out.blockerRetract;
            if (unlockFirst) {
                hw.blocker.setPosition(LR1Config.blockerPos(true));
                logic.unlockWritten(clock.seconds());       // review round 2: the open delay counts from HERE
            }
            // ---------- feed (kicker, indexer), rollers, then a LOCK last ----------
            if (hw.kicker != null) {
                double kick = out.kicker;
                if (LR1Config.BLOCKER_V17) {                // review G11: the proof-kick cutoff AT the write
                    kick = v17.kickerAtWrite(clock.seconds(), kick);
                }
                hw.kicker.setPower(kick);
                if (LR1Config.BLOCKER_V17) {
                    v17.kickerWritten(clock.seconds(), kick);   // the proof window starts at the first real write
                }
            }
            indexer.fwdCap.capA = LR1Config.BLOCKER_V17 ? out.indexerCapA : Double.NaN;   // v12.1: no cap
            indexer.set(t, out.indexer, out.readIndexerAmps);
            logic.feedWritten(clock.seconds());              // a close's still timers count from the real zero write
            rollers.set(t, out.rollers, out.readRollerAmps);
            if (hw.blocker != null && !unlockFirst) {
                hw.blocker.setPosition(LR1Config.blockerPos(false));
            }
            blockerOpen = hw.blocker != null && out.blockerRetract;
            logic.blockerWritten(clock.seconds());           // the close settle counts from the real write

            // ---------- scoop ----------
            switch (out.scoop) {
                case DEPLOY:
                    hw.servoTo(hw.scoop, LR1Config.SCOOP_DEPLOY_POS);
                    break;
                case STOW:
                    hw.servoTo(hw.scoop, LR1Config.SCOOP_STOW_POS);
                    break;
                case PWM_OFF:
                    hw.servoOff(hw.scoop);
                    break;
                default:
                    break;
            }

            // ---------- turret (by hand) ----------
            // review: a CURRENT trip keeps the absolute limits (the encoder still counts); an ENCODER trip disables the
            // jog for this OpMode (ManualLogic) and voids the carried zero - the limits are never widened
            if (logic.turretEncoderFault()) {
                if (rememberZero) {
                    TurretZeroMemory.invalidate();
                }
                rememberZero = false;
            } else if (rememberZero) {
                TurretZeroMemory.remember(turretTicks);     // carried zero kept up to date: the next OpMode keeps it
            } else if (out.turretPower != 0) {
                TurretZeroMemory.invalidate();              // moved with no zero: the main TeleOp must re-zero
            }
            LR1Hardware.power(hw.turret, out.turretPower);
            readTurretAmps = out.readTurretAmps;

            if (out.rumbleMs > 0) {
                DriverPad.rumble(gamepad1, gamepad2, out.rumbleMs);
            }

            log.row(t, in.lx, in.ly, in.rx, in.lt, in.rt, b(in.lb), b(in.rb), b(in.a), b(in.b), b(in.x), b(in.y),
                    b(in.up), b(in.down), b(in.left), b(in.right), b(in.l3), b(in.r3), b(in.start), b(in.back),
                    b(logic.flywheelOn()), shooter.rpm(), logic.targetRpm(), logic.feed.state(), indexer.lastOut(),
                    rollers.lastOut(), out.turretPower, logic.scoop.state(),
                    (shooter.faulted() ? "shooter " : "") + (indexer.jammed() ? "indexer " : "")
                            + (rollers.jammed() ? "rollers " : "") + (logic.turretTripped() ? "turret" : ""),
                    logic.lastButton().replace(',', ';'), shooter.amps(), shooter.diagnosis(),
                    headingDeg, out.drive[0], out.drive[1], out.drive[2], out.drive[3]);

            // ---------- screen ----------
            if (loop % 4 == 0) {
                telemetry.addLine("Last button: " + logic.lastButton());
                for (String w : out.warnings) {
                    telemetry.addLine("!! " + w);
                }
                telemetry.addLine("MANUAL (backup) - no auto-aim, aim by hand / by turning the robot");
                int p = logic.preset();
                telemetry.addData("Flywheel", "%s  %s %.0f RPM (R3 = next)  now %.0f  %.1f A  %s",
                        logic.flywheelOn() ? "ON" : "off", ManualLogic.PRESET_NAMES[p], ManualLogic.RPM_PRESETS[p],
                        shooter.rpm(), shooter.amps(), shooter.faulted() ? "FAULT: " + shooter.diagnosis().label
                                + " (Y re-arms)" : logic.atSpeed() ? "READY" : "");
                telemetry.addData("Feed", "%s  %s  kicker %s  shots %d", logic.feed.state(),
                        logic.volley() ? "SHOOTING (release RB = lock)" : "HOLD RB = shoot",
                        logic.kickerOn() ? "ON" : logic.kickerReady() ? "off (runs only while shooting)" : "off",
                        logic.shots());
                if (turretZero) {
                    telemetry.addData("Turret", "%.0f deg (zeroed; limits %.0f..%.0f; HOLD BACK + D-pad left/right)",
                            in.turretDeg, TurretMath.MIN_DEG + ManualLogic.TURRET_LIMIT_MARGIN_DEG,
                            TurretMath.MAX_DEG - ManualLogic.TURRET_LIMIT_MARGIN_DEG);
                } else {
                    telemetry.addData("Turret", "%+.0f deg from INIT - %s", in.turretDeg, ManualLogic.NO_ZERO);
                }
                telemetry.addData("Indexer / rollers", "%s / %s", indexer.jammed() ? "JAM (Y / B clears)" : "ok",
                        rollers.jammed() ? "JAM (Y / B clears)" : "ok");
                telemetry.addData("Scoop (A)", "%s  %s", logic.scoop.state(), LR1Hardware.pwmState(hw.scoop));
                if (LR1Config.BLOCKER_V17) {
                    telemetry.addData("Blocker v17", "%s  balls %s", v17.status(), v17.balls() < 0 ? "?" : v17.balls());
                }
                telemetry.addData("Pad", DriverPad.which(gamepad1, gamepad2));
                telemetry.addData("Not configured", hw.missingText());
                telemetry.addData("Battery", "%.1f V", volts);
                telemetry.update();
            }
        }
    }
}
