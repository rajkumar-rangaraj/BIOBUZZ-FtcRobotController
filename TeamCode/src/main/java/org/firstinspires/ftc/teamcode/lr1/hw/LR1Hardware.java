package org.firstinspires.ftc.teamcode.lr1.hw;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.CRServoImplEx;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareDevice;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.lr1.logic.StillWait;

import java.util.ArrayList;
import java.util.List;

/**
 * The ONLY LR1 class that calls hardwareMap. Every device is optional: a name that is missing from the active
 * configuration gives null here and is listed in {@link #missing}, so the bench OpModes run with only the parts that
 * are plugged in (e.g. just "indexer" on a Control Hub).
 *
 * Bulk reads: MANUAL mode, call {@link #refresh()} once at the top of every loop; encoder position + velocity of
 * every motor of a hub then cost ONE command per hub. Motor CURRENT is NOT part of the REV bulk data: every
 * {@link #amps(DcMotorEx)} call is its own hub command (~1.5-3 ms) - read only the currents you need.
 */
public class LR1Hardware {
    public final DcMotorEx fl, bl, fr, br, turret, shooter, indexer, rollers;
    public final CRServo kicker;
    public final Servo scoop, blocker;
    public final GoBildaPinpointDriver pinpoint;
    public final WebcamName webcam;
    /** v17 blocker: optional SPDT RETRACTED switch, NO + NC contacts on two digital channels (null = not fitted) */
    public final com.qualcomm.robotcore.hardware.DigitalChannel blockerSwitchNO, blockerSwitchNC;
    public final VoltageSensor battery;
    public final List<LynxModule> hubs;
    public final List<String> found = new ArrayList<>();
    public final List<String> missing = new ArrayList<>();
    public final List<String> warnings = new ArrayList<>();

    public LR1Hardware(HardwareMap hw) {
        hubs = hw.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }
        // 10 Dec: a Driver Hub STOP turns every servo's PWM off IN THE HUB, but the SDK's LynxServoController still
        // remembers "PWM on" (and the last position) and skips any write that matches - so the next OpMode's
        // setPosition / setPower never re-enabled the PWM: the kicker (and the gate test) worked once, then never.
        // Forget the cache at every OpMode start: the first write of each servo is sent again and enables its PWM.
        for (com.qualcomm.robotcore.hardware.ServoController c : hw.getAll(com.qualcomm.robotcore.hardware.ServoController.class)) {
            if (c instanceof com.qualcomm.hardware.lynx.LynxServoController) {
                try {
                    ((com.qualcomm.hardware.lynx.LynxServoController) c).forgetLastKnown();
                } catch (RuntimeException e) {
                    warnings.add("servo cache reset failed: " + e.getMessage());
                }
            }
        }
        VoltageSensor v = null;
        for (VoltageSensor s : hw.voltageSensor) {
            v = s;
            break;
        }
        battery = v;

        fl = motor(hw, LR1Config.FL, DcMotorSimple.Direction.FORWARD, DcMotor.ZeroPowerBehavior.BRAKE);   // 3 Dec: fronts flipped (front vs back fought)
        bl = motor(hw, LR1Config.BL, DcMotorSimple.Direction.REVERSE, DcMotor.ZeroPowerBehavior.BRAKE);
        fr = motor(hw, LR1Config.FR, DcMotorSimple.Direction.REVERSE, DcMotor.ZeroPowerBehavior.BRAKE);
        br = motor(hw, LR1Config.BR, DcMotorSimple.Direction.FORWARD, DcMotor.ZeroPowerBehavior.BRAKE);
        turret = motor(hw, LR1Config.TURRET, DcMotorSimple.Direction.FORWARD, DcMotor.ZeroPowerBehavior.BRAKE);
        shooter = motor(hw, LR1Config.SHOOTER, DcMotorSimple.Direction.FORWARD, DcMotor.ZeroPowerBehavior.FLOAT);
        indexer = motor(hw, LR1Config.INDEXER, DcMotorSimple.Direction.FORWARD, DcMotor.ZeroPowerBehavior.BRAKE);
        rollers = motor(hw, LR1Config.ROLLERS, DcMotorSimple.Direction.FORWARD, DcMotor.ZeroPowerBehavior.FLOAT);

        CRServo k = hw.tryGet(CRServo.class, LR1Config.KICKER);
        if (k == null && hw.tryGet(Servo.class, LR1Config.KICKER) != null) {
            warnings.add("kicker is configured as a Servo: change it to 'Continuous Rotation Servo'");
        }
        kicker = note(LR1Config.KICKER, k);
        if (kicker != null) {
            kicker.setDirection(LR1Config.KICKER_REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        }
        if (kicker instanceof CRServoImplEx) {
            ((CRServoImplEx) kicker).setPwmRange(new PwmControl.PwmRange(LR1Config.GOBILDA_PWM_MIN_US, LR1Config.GOBILDA_PWM_MAX_US));
        }
        scoop = positionServo(hw, LR1Config.SCOOP);
        blocker = positionServo(hw, LR1Config.BLOCKER);
        pinpoint = note(LR1Config.PINPOINT, hw.tryGet(GoBildaPinpointDriver.class, LR1Config.PINPOINT));
        if (pinpoint != null) {
            // SOFTWARE_PLAN "Pinpoint (v13)": 4-bar pods, X pod 30 mm LEFT of the centre, Y pod 174 mm BEHIND it
            configurePinpoint(pinpoint);
        }
        webcam = note(LR1Config.WEBCAM, hw.tryGet(WebcamName.class, LR1Config.WEBCAM));
        // optional: not listed as missing (most robots have none); only read with BLOCKER_V17
        // review G7: only with the v17 blocker - the event build (flag off) does no extra INIT hardware operation
        blockerSwitchNO = LR1Config.BLOCKER_V17 ? digitalIn(hw, LR1Config.BLOCKER_SWITCH_NO) : null;
        blockerSwitchNC = LR1Config.BLOCKER_V17 ? digitalIn(hw, LR1Config.BLOCKER_SWITCH_NC) : null;
        if (LR1Config.BLOCKER_V17 && (blockerSwitchNO == null) != (blockerSwitchNC == null)) {
            warnings.add("blocker switch: only ONE of blockerSwitchNO / blockerSwitchNC configured - inhibits the kick");
        }
        if (hubs.isEmpty()) {
            warnings.add("no REV hub found");
        }
    }

    /**
     * Pod type, offsets and directions (same numbers as lr1.pedro.LR1PedroConstants.localizerConfig). TODO(hardware):
     * the directions are a guess until LR1PinpointTest shows push forward = X up and push LEFT = Y up.
     */
    public static void configurePinpoint(GoBildaPinpointDriver p) {
        p.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        p.setOffsets(LR1Config.PINPOINT_X_POD_OFFSET_MM, LR1Config.PINPOINT_Y_POD_OFFSET_MM, DistanceUnit.MM);
        p.setEncoderDirections(PINPOINT_X_DIR, PINPOINT_Y_DIR);
    }

    public static final GoBildaPinpointDriver.EncoderDirection PINPOINT_X_DIR = GoBildaPinpointDriver.EncoderDirection.FORWARD;
    public static final GoBildaPinpointDriver.EncoderDirection PINPOINT_Y_DIR = GoBildaPinpointDriver.EncoderDirection.FORWARD;

    /**
     * 4 Dec (robot curved right: equal powers, FR ~7 % fewer counts): the hub's velocity control on the 4 drive motors
     * so every wheel holds the speed its power asks for. TeleOps / bench only - AUTO (Pedro) keeps raw power.
     */
    public void driveSpeedControl() {
        for (DcMotorEx m : new DcMotorEx[]{fl, bl, fr, br}) {
            if (m != null) {
                m.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            }
        }
    }

    private <T> T note(String name, T device) {
        (device == null ? missing : found).add(name);
        return device;
    }

    /**
     * Every motor encoder is reset here at every INIT - EXCEPT the turret's (review 1 Dec): its zero, made on the
     * alignment mark in AUTO's INIT, must reach the TeleOp (nobody may touch the robot in between).
     * lr1.subsystems.Turret carries it over through lr1.logic.TurretZeroMemory only when the encoder still reads where
     * it was last seen; otherwise the turret is "not zeroed" and does not move.
     */
    private DcMotorEx motor(HardwareMap hw, String name, DcMotorSimple.Direction dir, DcMotor.ZeroPowerBehavior zpb) {
        DcMotorEx m = note(name, hw.tryGet(DcMotorEx.class, name));
        if (m != null) {
            m.setDirection(dir);
            m.setZeroPowerBehavior(zpb);
            if (!LR1Config.TURRET.equals(name)) {
                m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            }
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m.setPower(0);
        }
        return m;
    }

    private Servo positionServo(HardwareMap hw, String name) {
        Servo s = note(name, hw.tryGet(Servo.class, name));
        if (s instanceof ServoImplEx) {
            ((ServoImplEx) s).setPwmRange(new PwmControl.PwmRange(LR1Config.GOBILDA_PWM_MIN_US, LR1Config.GOBILDA_PWM_MAX_US));
        }
        return s;
    }

    /** once per loop: fresh encoder data for every motor (one bulk command per hub) */
    public void refresh() {
        for (LynxModule hub : hubs) {
            hub.clearBulkCache();
        }
    }

    /**
     * MANUAL bulk caching: read every hub's bulk data NOW (the one read per hub per loop - the cached motor getters then
     * use it). false = a hub returned the SDK's zero-filled placeholder (LynxModule.BulkData.isFake: the read failed)
     * or threw - its encoder / velocity values are not readings this loop.
     */
    public boolean refreshBulk() {
        boolean ok = true;
        bulkOkByHub.clear();
        for (LynxModule hub : hubs) {
            boolean hubOk;
            try {
                hubOk = !hub.getBulkData().isFake();
            } catch (RuntimeException e) {
                hubOk = false;
            }
            bulkOkByHub.put(hub, hubOk);
            ok &= hubOk;
        }
        bulkAllOk = ok;
        return ok;
    }

    private final java.util.Map<LynxModule, Boolean> bulkOkByHub = new java.util.IdentityHashMap<>();
    private final java.util.Map<DcMotor, LynxModule> hubOfMotor = new java.util.IdentityHashMap<>();
    private boolean bulkAllOk = true;

    /** the ONE hub whose connection info equals the motor controller's (-1 = none or ambiguous: unknown hub) */
    static int matchHub(String motorInfo, String[] hubInfos) {
        int found = -1;
        for (int i = 0; motorInfo != null && i < hubInfos.length; i++) {
            if (motorInfo.equals(hubInfos[i])) {
                if (found >= 0) {
                    return -1;
                }
                found = i;
            }
        }
        return found;
    }

    /**
     * The last {@link #refreshBulk} of THIS motor's hub was real (review 10 Dec: a failed Expansion Hub read must not
     * void the Control Hub's readings). The hub is found by its connection info (LynxController.getConnectionInfo is
     * its module's); a motor whose hub cannot be found falls back to "every hub read OK".
     */
    public boolean bulkOk(DcMotor m) {
        if (m == null) {
            return bulkAllOk;
        }
        LynxModule hub = hubOfMotor.get(m);
        if (hub == null) {
            try {
                String info = m.getController().getConnectionInfo();
                String[] infos = new String[hubs.size()];
                for (int i = 0; i < infos.length; i++) {
                    infos[i] = hubs.get(i).getConnectionInfo();
                }
                int k = matchHub(info, infos);
                if (k >= 0) {
                    hub = hubs.get(k);
                    hubOfMotor.put(m, hub);
                }
            } catch (RuntimeException e) {
                hub = null;
            }
        }
        Boolean ok = hub == null ? null : bulkOkByHub.get(hub);
        return ok == null ? bulkAllOk : ok;
    }

    public boolean has(Object device) {
        return device != null;
    }

    public double volts() {
        return battery == null ? Double.NaN : battery.getVoltage();
    }

    private com.qualcomm.robotcore.hardware.DigitalChannel digitalIn(HardwareMap hw, String name) {
        com.qualcomm.robotcore.hardware.DigitalChannel c = hw.tryGet(
                com.qualcomm.robotcore.hardware.DigitalChannel.class, name);
        if (c != null) {
            try {
                c.setMode(com.qualcomm.robotcore.hardware.DigitalChannel.Mode.INPUT);
            } catch (RuntimeException e) {
                warnings.add(name + ": cannot set INPUT (" + e.getMessage() + ")");
            }
        }
        return c;
    }

    /** v17: the SPDT switch is (at least partly) configured */
    public boolean blockerSwitchPresent() {
        return blockerSwitchNO != null || blockerSwitchNC != null;
    }

    /**
     * v17: the RETRACTED switch now - true = pressed, false = released, null = INVALID (one channel missing, unplugged =
     * both HIGH, a zero-filled failed read = both LOW, or a read error): {@link LR1Config#decodeBlockerSwitch}.
     * BlockerV17 also needs several equal samples and a fresh press.
     */
    public Boolean blockerSwitchPressed() {
        if (blockerSwitchNO == null || blockerSwitchNC == null) {
            return null;
        }
        try {
            return LR1Config.decodeBlockerSwitch(blockerSwitchNO.getState(), blockerSwitchNC.getState());
        } catch (RuntimeException e) {
            return null;
        }
    }

    public static double amps(DcMotorEx m) {
        return m == null ? Double.NaN : m.getCurrent(CurrentUnit.AMPS);
    }

    public static void power(DcMotorEx m, double p) {
        if (m != null) {
            m.setPower(Range.clip(p, -1, 1));
        }
    }

    /** the turret has no raw power path: every turret power goes through lr1.subsystems.Turret (limits + guard) */

    /** per-servo PWM off (v10.1): never getController().pwmDisable() - that switches off every servo of the hub */
    public static void pwm(Object servo, boolean on) {
        if (servo instanceof ServoImplEx) {
            if (on) {
                ((ServoImplEx) servo).setPwmEnable();
            } else {
                ((ServoImplEx) servo).setPwmDisable();
            }
        } else if (servo instanceof CRServoImplEx) {
            if (on) {
                ((CRServoImplEx) servo).setPwmEnable();
            } else {
                ((CRServoImplEx) servo).setPwmDisable();
            }
        }
    }

    public static String pwmState(Object servo) {
        if (servo instanceof ServoImplEx) {
            return ((ServoImplEx) servo).isPwmEnabled() ? "PWM on" : "PWM OFF";
        }
        if (servo instanceof CRServoImplEx) {
            return ((CRServoImplEx) servo).isPwmEnabled() ? "PWM on" : "PWM OFF";
        }
        return servo == null ? "missing" : "?";
    }

    /** where the configuration put a device, e.g. "Expansion Hub 2 port 2" - shown next to the planned port */
    public static String where(HardwareDevice d) {
        if (d == null) {
            return "MISSING";
        }
        try {
            return d.getConnectionInfo();
        } catch (RuntimeException e) {
            return "?";
        }
    }

    public DcMotorEx motorByName(String name) {
        switch (name) {
            case LR1Config.FL: return fl;
            case LR1Config.BL: return bl;
            case LR1Config.FR: return fr;
            case LR1Config.BR: return br;
            case LR1Config.TURRET: return turret;
            case LR1Config.SHOOTER: return shooter;
            case LR1Config.INDEXER: return indexer;
            case LR1Config.ROLLERS: return rollers;
            default: return null;
        }
    }

    public Servo servoByName(String name) {
        switch (name) {
            case LR1Config.SCOOP: return scoop;
            case LR1Config.BLOCKER: return blocker;
            default: return null;
        }
    }

    public HardwareDevice deviceByName(String name) {
        DcMotorEx m = motorByName(name);
        if (m != null) {
            return m;
        }
        switch (name) {
            case LR1Config.KICKER: return kicker;
            case LR1Config.SCOOP: return scoop;
            case LR1Config.BLOCKER: return blocker;
            case LR1Config.PINPOINT: return pinpoint;
            case LR1Config.WEBCAM: return webcam;
            default: return null;
        }
    }

    /**
     * Safe stop (end of every OpMode, B, faults): feed first (kicker, indexer), then every motor, then the blocker to
     * BLOCK - the pin never moves while the kicker or indexer is still commanded to push a ball. The scoop keeps its
     * PWM only when it was commanded to STOW and has had time to get there (resting); anywhere else (mid-swing,
     * deployed, unknown) its PWM goes OFF so it never keeps driving after a stop or a crash. Best effort per device
     * (review 1 Dec #9): one command that throws (a disconnected hub) never skips the others. After a Driver Station
     * STOP the SDK refuses the servo writes ({@link #dangerousWritesBlocked()}); its hub failsafe has already stopped
     * the motors and turned the servo PWM off.
     */
    public void stopAll() {
        stopAll(true);
    }

    /**
     * @param block false = leave the blocker where it is (the caller BLOCKs once the feed is still, see
     *              {@link #blockWhenFeedStill}); everything else stops at once as in {@link #stopAll()}
     */
    public void stopAll(boolean block) {
        if (kicker != null) {
            safely(() -> kicker.setPower(0));
        }
        safely(() -> power(indexer, 0));
        for (DcMotorEx m : new DcMotorEx[]{fl, bl, fr, br, turret, shooter, rollers}) {
            safely(() -> power(m, 0));
        }
        if (blocker != null && block) {
            safely(() -> blocker.setPosition(LR1Config.BLOCKER_BLOCK_POS));
        }
        if (scoop != null && !scoopRestingAtStow()) {
            safely(() -> servoOff(scoop));
        }
    }

    /**
     * true = the SDK refuses "dangerous" hub writes now (servo positions, non-zero motor power): SDK 12 sets this in
     * OpModeManagerImpl.callActiveOpModeStop() BEFORE stop() interrupts the OpMode, right after the hub failsafe
     * (motors off, servo PWM off); LynxModule.sendCommand then NACKs them with CANCELLED_FOR_SAFETY. Zero power, motor
     * modes and every read still go through. Unknown (other SDK) = true.
     */
    public static boolean dangerousWritesBlocked() {
        try {
            return com.qualcomm.robotcore.eventloop.opmode.OpModeManagerImpl.shouldPreventDangerousHardwareAccess();
        } catch (Throwable e) {
            return true;
        }
    }

    /**
     * After {@code stopAll(false)} with the blocker RETRACTED: wait until the indexer encoder has been still
     * (< LR1Config.INDEXER_STILL_TPS = 45 ticks/s; 11 Dec: a parked encoder reads +-20) for {@code stillS} - the kicker has no feedback, so the same wait covers its coast - and BLOCK
     * ONLY when that stillness was confirmed AND the SDK still accepts servo writes. If the deadline ({@code maxS})
     * comes first the blocker is LEFT RETRACTED (closing on a feed that may still move could pinch a ball; a limp /
     * open blocker is the lesser evil - see the BENCH CHECK in README_LR1.md). The interrupt does not cut the wait
     * short ({@link StillWait}: no interruptible sleep, the flag is cleared); the caller restores it at the very end.
     * Only useful while {@link #dangerousWritesBlocked()} is false (a crash inside the OpMode): after a Driver Station
     * STOP the SDK's failsafe has already turned the servo PWM off and refuses the write.
     *
     * @return true = an interrupt arrived meanwhile (restore it when done)
     */
    public boolean blockWhenFeedStill(double stillS, double maxS) {
        if (blocker == null) {
            return Thread.interrupted();
        }
        StillWait.Result r = StillWait.blockWhenStill(StillWait.SYSTEM, StillWait.PARK, this::refresh,
                () -> indexer == null ? 0 : indexer.getVelocity(), LR1Config.INDEXER_STILL_TPS, stillS, maxS, LR1Hardware::dangerousWritesBlocked,
                () -> blocker.setPosition(LR1Config.BLOCKER_BLOCK_POS));
        return r.interrupted | Thread.interrupted();
    }

    private static void safely(Runnable r) {
        try {
            r.run();
        } catch (RuntimeException ignored) {
            // keep stopping the rest
        }
    }

    private double scoopCmdPos = Double.NaN;
    private long scoopCmdNs = 0;

    /** PWM on + position; use this (not setPosition) for the scoop so stopAll knows where it is going */
    public void servoTo(Servo s, double pos) {
        if (s == null) {
            return;
        }
        // position FIRST: enabling a never-positioned Lynx servo NACKs (SERVO_NOT_CONFIG_BEFORE_ENABLED, 10 Dec)
        s.setPosition(pos);
        pwm(s, true);
        if (s == scoop) {
            scoopCmdPos = pos;
            scoopCmdNs = System.nanoTime();
        }
    }

    /** this servo's PWM off (limp) */
    public void servoOff(Servo s) {
        pwm(s, false);
        if (s != null && s == scoop) {
            scoopCmdPos = Double.NaN;
        }
    }

    /** the scoop was last commanded to STOW at least SCOOP_MOVE_S ago (and its PWM is still on) */
    public boolean scoopRestingAtStow() {
        return scoopCmdPos == LR1Config.SCOOP_STOW_POS
                && (System.nanoTime() - scoopCmdNs) / 1e9 >= LR1Config.SCOOP_MOVE_S;
    }

    public String missingText() {
        return missing.isEmpty() ? "none" : String.join(", ", missing);
    }
}
