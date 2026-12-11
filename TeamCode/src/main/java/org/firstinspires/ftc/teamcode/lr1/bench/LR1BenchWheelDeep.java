package org.firstinspires.ftc.teamcode.lr1.bench;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.lr1.hw.CsvLog;
import org.firstinspires.ftc.teamcode.lr1.hw.LR1Config;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;

/**
 * 5 Dec: deeper per-wheel check, wheels in the AIR (touch nothing). PLAY, then A. About 2.5 minutes. BACK = stop.
 * Order run: ZERO, TOGETHER, COAST, START (START is last because the wheels barely move in it).
 * 0 ZERO     - all motors off for 1 s; each port's current reading at rest is subtracted later.
 * 1 START    - each wheel alone, power ramps up from 0 until it turns; 3 tries per direction, median shown.
 * 2 COAST    - each wheel alone at 0.6, power cut (FLOAT); time to slow from {@value #BAND_HI} to {@value #BAND_LO} t/s,
 *              both directions. Same speed band for every wheel, so a faster wheel gets no head start.
 * 3 TOGETHER - all 4 at raw 0.5 at the same time, {@value #REPEATS}x forward and back: speed AND current.
 *              Faster with LESS current = less friction. Faster with SAME/MORE current = motor/electrical.
 * Run it again after swapping motor cables between ports (e.g. BL<->BR at the hubs): if "fast" moves with the
 * PORT name it's the hub port/cable; if it stays with the wheel it's that motor or corner. CSV: /sdcard/lr1/wheeldeep_*.
 */
@Disabled // 11 Dec OpMode cleanup: drive diagnosis done
@TeleOp(name = "LR1 Wheel Deep Test (wheels in the air)", group = "LR1 Bench")
public class LR1BenchWheelDeep extends LinearOpMode {
    static final double RAMP_STEP = 0.005, RAMP_DT_S = 0.08, RAMP_MAX = 0.30, MOVING_TPS = 25;
    static final int START_TRIES = 3;
    static final double COAST_POWER = 0.6, COAST_SPIN_S = 1.5, BAND_HI = 1200, BAND_LO = 300, COAST_MAX_S = 3.0;
    static final double TOG_POWER = 0.5, TOG_S = 3.0, TOG_MEAN_S = 2.0;
    static final int REPEATS = 3;

    private final String[] names = {LR1Config.FL, LR1Config.BL, LR1Config.FR, LR1Config.BR};
    private final DcMotorEx[] m = new DcMotorEx[4];
    private final double[] vel = new double[4], amps = new double[4], zeroAmps = new double[4];
    private final int[] pos = new int[4];
    private final String[] start = new String[4], coast = new String[4];
    private final double[][] togVel = new double[2][4], togAmp = new double[2][4];
    private final int[] togN = new int[2];
    private List<LynxModule> hubs;
    private final List<VoltageSensor> volts = new ArrayList<>();
    private CsvLog log;
    private boolean stopped;
    private final ElapsedTime clock = new ElapsedTime();

    @Override
    public void runOpMode() {
        DcMotorSimple.Direction[] dirs = {DcMotorSimple.Direction.FORWARD, DcMotorSimple.Direction.REVERSE,
                DcMotorSimple.Direction.REVERSE, DcMotorSimple.Direction.FORWARD};   // as LR1Hardware: + = forward
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule h : hubs) h.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        for (VoltageSensor v : hardwareMap.voltageSensor) volts.add(v);
        for (int i = 0; i < 4; i++) {
            try {
                m[i] = hardwareMap.get(DcMotorEx.class, names[i]);
                m[i].setDirection(dirs[i]);
                m[i].setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
                m[i].setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                m[i].setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
                m[i].setPower(0);
            } catch (Exception e) {
                m[i] = null;
            }
            start[i] = m[i] == null ? "MISSING" : "-";
            coast[i] = m[i] == null ? "MISSING" : "-";
        }
        telemetry.addLine("Wheels must touch NOTHING. PLAY, then press A.");
        telemetry.update();
        waitForStart();
        while (opModeIsActive() && !gamepad1.a) {
            telemetry.addLine("Wheels in the air? Press A to start (about 2.5 min). BACK stops.");
            telemetry.update();
            idle();
        }
        log = new CsvLog("wheeldeep", "t", "test", "wheel", "power", "vel", "pos", "amps", "volts1", "volts2");
        try {
            zero();
            for (int r = 0; r < REPEATS && ok(); r++) {
                together(+TOG_POWER, 0);
                together(-TOG_POWER, 1);
            }
            for (int i = 0; i < 4 && ok(); i++) if (m[i] != null) coast[i] = coastTest(i);
            for (int i = 0; i < 4 && ok(); i++) if (m[i] != null) start[i] = startTest(i);
        } finally {
            for (DcMotorEx x : m) if (x != null) x.setPower(0);
            log.close();
        }
        while (opModeIsActive()) {
            show(stopped ? "STOPPED by BACK - results incomplete" : "DONE");
            idle();
        }
    }

    private boolean ok() {
        if (gamepad1.back) stopped = true;
        return opModeIsActive() && !stopped;
    }

    /** One hardware read per loop: bulk velocity/position (+ current if asked). */
    private void sample(boolean withAmps) {
        for (LynxModule h : hubs) h.clearBulkCache();
        for (int i = 0; i < 4; i++) {
            if (m[i] == null) continue;
            vel[i] = m[i].getVelocity();
            pos[i] = m[i].getCurrentPosition();
            if (withAmps) amps[i] = m[i].getCurrent(CurrentUnit.AMPS) - zeroAmps[i];
        }
    }

    private void row(String test, int i, double p) {
        double v1 = volts.size() > 0 ? volts.get(0).getVoltage() : 0, v2 = volts.size() > 1 ? volts.get(1).getVoltage() : 0;
        log.row(clock.seconds(), test, names[i], p, vel[i], pos[i], amps[i], v1, v2);
    }

    private void rowFast(String test, int i, double p) {
        log.row(clock.seconds(), test, names[i], p, vel[i], pos[i], "", "", "");
    }

    /** Current reading of every port at rest; subtracted from all later readings. */
    private void zero() {
        double[] sum = new double[4];
        int n = 0;
        ElapsedTime st = new ElapsedTime();
        while (ok() && st.seconds() < 1.0) {
            for (int i = 0; i < 4; i++) if (m[i] != null) sum[i] += m[i].getCurrent(CurrentUnit.AMPS);
            n++;
            show("0 ZERO - reading current at rest");
        }
        for (int i = 0; i < 4; i++) zeroAmps[i] = n > 0 ? sum[i] / n : 0;
    }

    /** Ramp power up until the wheel turns; 3 tries per direction (each starts at a new wheel angle). */
    private String startTest(int i) {
        StringBuilder sb = new StringBuilder();
        for (int sign = 1; sign >= -1 && ok(); sign -= 2) {
            double[] found = new double[START_TRIES];
            for (int k = 0; k < START_TRIES && ok(); k++) {
                double p = 0;
                found[k] = Double.NaN;
                while (ok() && p <= RAMP_MAX) {
                    m[i].setPower(sign * p);
                    sleep((long) (RAMP_DT_S * 1000));
                    sample(true);
                    row("start", i, sign * p);
                    if (Math.abs(vel[i]) > MOVING_TPS) {
                        found[k] = p;
                        break;
                    }
                    p += RAMP_STEP;
                    show(String.format(Locale.US, "1 START %s %s try %d  power %.3f - tiny nudge, wheel barely moves (normal)",
                            names[i], sign > 0 ? "fwd" : "back", k + 1, p));
                }
                m[i].setPower(0);
                sleep(500);
            }
            sb.append(sign > 0 ? "fwd " : " | back ").append(median(found));
        }
        return sb.toString();
    }

    private String median(double[] a) {
        double[] s = a.clone();
        Arrays.sort(s);   // NaN (never turned) sorts last
        double med = s[s.length / 2];
        return Double.isNaN(med) ? ">" + RAMP_MAX : String.format(Locale.US, "%.3f", med);
    }

    /** Spin at +-0.6, cut power, time the fall from BAND_HI to BAND_LO t/s. Fast loop: velocity only, no telemetry. */
    private String coastTest(int i) {
        StringBuilder sb = new StringBuilder();
        for (int sign = 1; sign >= -1 && ok(); sign -= 2) {
            m[i].setPower(sign * COAST_POWER);
            ElapsedTime st = new ElapsedTime();
            show("2 COAST " + names[i] + (sign > 0 ? " fwd" : " back") + " spinning up");
            while (ok() && st.seconds() < COAST_SPIN_S) {
                sample(false);
                rowFast("spin", i, sign * COAST_POWER);
            }
            sample(false);
            double v0 = Math.abs(vel[i]);
            m[i].setPower(0);
            st.reset();
            double tHi = -1, tLo = -1;
            int loops = 0;
            while (ok() && st.seconds() < COAST_MAX_S) {
                sample(false);
                double t = st.seconds(), v = Math.abs(vel[i]);
                rowFast("coast", i, 0);
                loops++;
                if (tHi < 0 && v <= BAND_HI) tHi = t;
                if (v <= BAND_LO) {
                    tLo = t;
                    break;
                }
            }
            String r;
            if (v0 < BAND_HI) r = String.format(Locale.US, "start %.0f<%.0f?", v0, BAND_HI);
            else if (tHi < 0 || tLo < 0) r = "no stop?";
            else r = String.format(Locale.US, "%.0f ms (%d samples)", 1000 * (tLo - tHi), loops);
            sb.append(sign > 0 ? "fwd " : " | back ").append(r);
            sleep(600);
        }
        return sb.toString();
    }

    /** All wheels at the same raw power at once; mean speed and current of the last TOG_MEAN_S. */
    private void together(double p, int k) {
        for (DcMotorEx x : m) if (x != null) x.setPower(p);
        ElapsedTime st = new ElapsedTime();
        double[] vs = new double[4], as = new double[4];
        int n = 0;
        while (ok() && st.seconds() < TOG_S) {
            sample(true);
            for (int i = 0; i < 4; i++) if (m[i] != null) row(p > 0 ? "tog_fwd" : "tog_back", i, p);
            if (st.seconds() >= TOG_S - TOG_MEAN_S) {
                for (int i = 0; i < 4; i++) {
                    vs[i] += Math.abs(vel[i]);
                    as[i] += amps[i];
                }
                n++;
            }
            show(String.format(Locale.US, "3 TOGETHER %+.1f", p));
        }
        for (DcMotorEx x : m) if (x != null) x.setPower(0);
        if (ok() && n > 0) {   // only complete runs count
            for (int i = 0; i < 4; i++) {
                togVel[k][i] += vs[i] / n;
                togAmp[k][i] += as[i] / n;
            }
            togN[k]++;
        }
        sleep(1200);
    }

    private void show(String now) {
        telemetry.addLine(now);
        telemetry.addLine("1 START power, median of 3 (lower = freer):");
        for (int i = 0; i < 4; i++) telemetry.addData("  " + names[i], start[i]);
        telemetry.addLine("2 COAST " + (int) BAND_HI + "->" + (int) BAND_LO + " t/s (longer = freer):");
        for (int i = 0; i < 4; i++) telemetry.addData("  " + names[i], coast[i]);
        for (int k = 0; k < 2; k++) {
            if (togN[k] == 0) continue;
            double avg = 0;
            int present = 0;
            for (int i = 0; i < 4; i++) if (m[i] != null) {
                avg += togVel[k][i] / togN[k];
                present++;
            }
            avg /= Math.max(present, 1);
            telemetry.addLine(String.format(Locale.US, "3 TOGETHER %s x%d (speed, %% vs avg, amps):", k == 0 ? "fwd" : "back", togN[k]));
            for (int i = 0; i < 4; i++) {
                if (m[i] == null) continue;
                double v = togVel[k][i] / togN[k];
                telemetry.addData("  " + names[i], "%.0f t/s (%+.1f%%)  %.2f A", v, 100 * (v / avg - 1), togAmp[k][i] / togN[k]);
            }
        }
        if (log != null) telemetry.addData("Log", log.status());
        telemetry.update();
    }
}
