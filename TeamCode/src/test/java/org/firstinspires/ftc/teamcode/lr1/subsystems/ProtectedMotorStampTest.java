package org.firstinspires.ftc.teamcode.lr1.subsystems;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.junit.Test;

import java.lang.reflect.Proxy;

/** review round 22: ProtectedMotor's reading stamps - on its own I/O clock, and a new segment at a guard retry */
public class ProtectedMotorStampTest {
    double amps = 0.5, vel = 700, now = 0;

    DcMotorEx motor() {
        return (DcMotorEx) Proxy.newProxyInstance(DcMotorEx.class.getClassLoader(), new Class<?>[]{DcMotorEx.class},
                (proxy, m, args) -> {
                    switch (m.getName()) {
                        case "getVelocity":
                            return vel;
                        case "getCurrent":
                            return amps;
                        case "hashCode":
                            return System.identityHashCode(proxy);
                        case "equals":
                            return proxy == args[0];
                        default:
                            Class<?> r = m.getReturnType();
                            if (r == boolean.class) {
                                return false;
                            }
                            if (r == int.class) {
                                return 0;
                            }
                            if (r == double.class) {
                                return 0.0;
                            }
                            return null;
                    }
                });
    }

    /** #4: the power went on 40 ms into a slow loop; the next read 5 ms later is 5 ms old - not one loop (20 ms) */
    @Test
    public void stampsAreTakenAtTheIo() {
        ProtectedMotor pm = new ProtectedMotor("rollers", motor());
        double[] clock = {10.000};
        pm.clock = () -> clock[0];
        pm.set(1.00, 0, true);
        clock[0] = 10.000;
        // loop at t = 1.02: read at 10.000 ... a slow hub write: the power goes on at 10.040
        pm.clock = new java.util.function.DoubleSupplier() {
            int calls = 0;

            @Override
            public double getAsDouble() {
                return calls++ == 0 ? 10.000 : 10.040;
            }
        };
        pm.set(1.02, 0.3, true);
        pm.clock = () -> 10.045;                             // next loop (t = 1.04) reads quickly
        pm.set(1.04, 0.3, true);
        assertEquals(0.005, pm.lastAmpsT() - pm.lastAmpsSegT0(), 1e-9);
    }

    /** #3: a held command through a guard OFF / retry: the retry starts a new segment (its spin-up is young) */
    @Test
    public void aRetryStartsANewSegment() {
        ProtectedMotor pm = new ProtectedMotor("rollers", motor());
        double[] c = {0};
        pm.clock = () -> c[0];
        double t = 0;
        vel = 0;                                             // stalled: the guard trips after 0.3 s, OFF 0.5 s
        boolean wasOff = false, retried = false;
        double retryT = Double.NaN;
        for (int i = 0; i < 80; i++) {
            t += 0.02;
            c[0] = t;
            double out = pm.set(t, 0.3, true);
            if (out == 0) {
                wasOff = true;
            } else if (wasOff && !retried) {
                retried = true;
                retryT = t;
                vel = 700;
            }
        }
        assertTrue(retried);
        pm.set(retryT + 1, 0.3, true);
        // the segment of the latest reading started at the retry, not when the command went on (t = 0.02)
        assertEquals(retryT, pm.lastAmpsSegT0(), 1e-9);
    }

    /** #3 (round 23): with freshen, the speed is read fresh right before the current: no skew, a paired speed */
    @Test
    public void theSpeedIsFreshenedWithTheCurrent() {
        ProtectedMotor pm = new ProtectedMotor("rollers", motor());
        double[] c = {5.0};
        pm.clock = () -> c[0];
        boolean[] fresh = {false};
        pm.freshen = () -> fresh[0] = true;
        vel = 321;
        pm.set(1, 0.3, true);
        assertTrue(fresh[0]);
        assertEquals(321, pm.lastAmpsVel(), 1e-9);
        assertEquals(0, pm.lastSkewS(), 1e-9);
    }

    /** #3: a cached speed 30 ms older than the current read: the pair has no speed (NaN, not judged) */
    @Test
    public void aSkewedPairHasNoSpeed() {
        ProtectedMotor pm = new ProtectedMotor("rollers", motor());
        pm.clock = () -> 5.030;
        pm.velCacheTime = () -> 5.000;                       // the loop's bulk read
        pm.set(1, 0.3, true);
        assertTrue(Double.isNaN(pm.lastAmpsVel()));
        assertEquals(0.030, pm.lastSkewS(), 1e-9);
        pm.velCacheTime = () -> 5.025;
        pm.set(1.02, 0.3, true);
        assertEquals(vel, pm.lastAmpsVel(), 1e-9);
    }
}
