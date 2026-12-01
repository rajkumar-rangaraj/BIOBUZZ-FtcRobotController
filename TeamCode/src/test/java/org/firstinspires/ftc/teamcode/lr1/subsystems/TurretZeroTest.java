package org.firstinspires.ftc.teamcode.lr1.subsystems;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.lr1.logic.TurretGuard;
import org.firstinspires.ftc.teamcode.lr1.logic.TurretZeroMemory;
import org.junit.Before;
import org.junit.Test;

import java.lang.reflect.Proxy;

/** review 4 #3: a re-zero must not trip the guard's JUMP through a stale (MANUAL bulk-cached) encoder read */
public class TurretZeroTest {
    /** a turret motor whose position read is a bulk cache: STOP_AND_RESET changes the encoder, not the cache */
    static final class FakeEncoderMotor {
        double encoder, cache, power;

        FakeEncoderMotor(double ticks) {
            encoder = cache = ticks;
        }

        void refresh() {
            cache = encoder;
        }

        DcMotorEx motor() {
            return (DcMotorEx) Proxy.newProxyInstance(DcMotorEx.class.getClassLoader(), new Class<?>[]{DcMotorEx.class},
                    (proxy, m, args) -> {
                        switch (m.getName()) {
                            case "getCurrentPosition":
                                return (int) Math.round(cache);
                            case "getVelocity":
                                return 0.0;
                            case "getCurrent":
                                return 0.3;
                            case "setPower":
                                power = (Double) args[0];
                                return null;
                            case "setMode":
                                if (args[0] == DcMotor.RunMode.STOP_AND_RESET_ENCODER) {
                                    encoder = 0;
                                }
                                return null;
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
    }

    @Before
    public void forgetZero() {
        TurretZeroMemory.invalidate();
    }

    /** the TeleOp loop order: refresh, (zero this loop?), drive */
    private static void loops(Turret turret, FakeEncoderMotor f, double t0, int n) {
        for (int i = 1; i <= n; i++) {
            f.refresh();
            turret.drive(t0 + 0.02 * i, 0.12, true);
        }
    }

    @Test
    public void zeroThenDriveInTheSameLoopNeverJumps() {
        FakeEncoderMotor f = new FakeEncoderMotor(1000);   // ~340 deg of encoder count before the re-zero
        Turret turret = new Turret(f.motor());
        assertFalse(turret.zeroed());
        turret.zeroOnMark(null);                          // worst case: nobody clears the cache
        assertEquals(1000, turret.ticks(), 0.0);          // stale read in this loop
        f.power = 0.5;
        assertEquals(0.0, turret.drive(0.0, 0.12, true), 0.0);   // the zero's loop is skipped: power 0, no sample
        assertEquals(0.0, f.power, 0.0);
        loops(turret, f, 0.0, 10);
        assertEquals(TurretGuard.Fault.NONE, turret.guard().fault());
        assertTrue(TurretZeroMemory.valid());
    }

    @Test
    public void anEncoderFaultInvalidatesTheZeroForTheNextOpMode() {
        FakeEncoderMotor f = new FakeEncoderMotor(0);
        Turret turret = new Turret(f.motor());
        turret.zeroOnMark(f::refresh);
        turret.drive(0.0, 0.12, true);
        loops(turret, f, 0.0, 40);                        // power on, the count never moves (E-TUR unplugged)
        assertEquals(TurretGuard.Fault.ENCODER, turret.guard().fault());
        assertFalse(TurretZeroMemory.valid());
        assertFalse(TurretZeroMemory.carryOver(f.cache));
    }

    @Test
    public void zeroClearsTheBulkCache() {
        FakeEncoderMotor f = new FakeEncoderMotor(1000);
        Turret turret = new Turret(f.motor());
        turret.zeroOnMark(f::refresh);
        assertEquals(0, turret.ticks(), 0.0);              // fresh read right after the zero
        assertTrue(turret.zeroSettling());
        turret.drive(0.0, 0.12, true);
        assertFalse(turret.zeroSettling());
        loops(turret, f, 0.0, 10);
        assertEquals(TurretGuard.Fault.NONE, turret.guard().fault());
    }
}
