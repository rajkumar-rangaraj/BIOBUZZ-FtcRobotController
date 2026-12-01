package org.firstinspires.ftc.teamcode.lr1.logic;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class G407CounterTest {
    private static final double E = 1e-9;

    @Test
    public void burstThenSingleThenFull() {
        G407Counter c = new G407Counter();
        assertEquals(G407Counter.Mode.BURST, c.mode());
        assertEquals(0.8, c.rollerPower(0, true), E);
        assertEquals(0.0, c.rollerPower(0, false), E);
        c.onCountEdge(1.0);
        assertEquals(1, c.held());
        assertEquals(-0.4, c.rollerPower(1.1, true), E);              // reverse pulse after every edge
        assertEquals(0.0, c.rollerPower(1.3, true), E);               // pulse over, but the edge is not checked yet
        c.onPackReading(1.3, 1);
        assertEquals(0.8, c.rollerPower(1.3, true), E);
        c.onCountEdge(2.0);
        c.onPackReading(2.2, 2);
        assertEquals(G407Counter.Mode.SINGLE, c.mode());
        assertEquals(0.4, c.rollerPower(2.3, true), E);
        c.onCountEdge(3.0);
        c.onPackReading(3.2, 3);
        c.onCountEdge(4.0);
        assertEquals(4, c.held());
        assertEquals(G407Counter.Mode.FULL, c.mode());
        assertTrue(c.takeFullEvent());
        assertFalse(c.takeFullEvent());
        assertEquals(-1.0, c.rollerPower(4.01, true), E);             // -1.0 at once
        assertEquals(-1.0, c.rollerPower(4.45, true), E);
        assertEquals(0.0, c.rollerPower(4.6, true), E);               // then stop: never IN at 4
    }

    @Test
    public void everyNewGripOrEdgeMakesTheOldPackAgreementStale() {
        G407Counter c = new G407Counter();
        c.onCountEdge(0.0);
        c.onPackReading(0.3, 1);
        assertTrue(c.packAgrees());
        assertEquals(0.8, c.rollerPower(0.4, true), E);
        c.onGrip(1.0, 1);                                             // new grip: the old check no longer counts
        assertFalse(c.packAgrees());
        assertEquals(0.0, c.rollerPower(1.05, true), E);
        c.onPackReading(1.1, 1);
        assertEquals(0.8, c.rollerPower(1.15, true), E);
        c.onCountEdge(2.0);
        assertEquals(0.0, c.rollerPower(2.3, true), E);               // after the pulse: still waits for the check
        c.onShot();                                                   // a shot does not prove the pack
        assertEquals(0.0, c.rollerPower(2.4, true), E);
    }

    @Test
    public void countEdgeWithFourHeldRejectsAtFullPower() {
        G407Counter c = new G407Counter();
        c.setHeld(4);
        c.onCountEdge(1.0);
        assertEquals(4, c.held());
        assertEquals(-1.0, c.rollerPower(1.01, true), E);             // not the -0.4 pulse
        assertEquals(-1.0, c.rollerPower(1.28, true), E);
        assertTrue(c.takeDisagreeEvent());
    }

    @Test
    public void neverMoreThanFour() {
        G407Counter c = new G407Counter();
        for (int i = 0; i < 7; i++) {
            c.onCountEdge(i);
        }
        assertEquals(4, c.held());
        c.onPackReading(10, 6);
        assertEquals(4, c.held());
    }

    @Test
    public void gripsThatWouldMakeFiveReverseAtOnce() {
        G407Counter c = new G407Counter();
        c.setHeld(3);
        c.onGrip(5.0, 1);                                             // the legal 4th ball: taken (pack check first)
        assertEquals(0.0, c.rollerPower(5.01, true), E);
        c.onGrip(5.1, 1);                                             // a second grip at held 3 would make 5
        assertEquals(-1.0, c.rollerPower(5.11, true), E);
        G407Counter d = new G407Counter();
        d.setHeld(2);
        d.onGrip(5.0, 1);
        assertEquals(0.0, d.rollerPower(5.01, true), E);              // waits for the grip's pack check
        d.onGrip(5.1, 1);                                             // SINGLE: a 2nd grip in 0.3 s = one at a time
        assertEquals(-1.0, d.rollerPower(5.11, true), E);
        G407Counter b = new G407Counter();
        b.setHeld(1);
        b.onGrip(5.0, 2);                                             // BURST: 1 held + 2 side by side = 3: ok
        assertEquals(0.0, b.rollerPower(5.01, true), E);
        b.onGrip(5.1, 1);                                             // 1 + 3 grips reaches 4: reverse
        assertEquals(-1.0, b.rollerPower(5.11, true), E);
        G407Counter f = new G407Counter();
        f.setHeld(4);
        f.onGrip(5.0, 1);                                             // FULL: any grip
        assertEquals(-1.0, f.rollerPower(5.01, true), E);
    }

    @Test
    public void gripWithoutAnEdgeRejectsAndAsksForAPackCheck() {
        G407Counter c = new G407Counter();
        c.onGrip(1.0, 1);
        c.onPackReading(1.05, 0);
        assertFalse(c.packCheckWanted());
        assertEquals(0.8, c.rollerPower(1.5, true), E);
        assertEquals(-1.0, c.rollerPower(1.61, true), E);
        assertTrue(c.packCheckWanted());
    }

    @Test
    public void packFiveEjects() {
        G407Counter c = new G407Counter();
        c.setHeld(4);
        c.onPackReading(2.0, 5);
        assertEquals(-1.0, c.rollerPower(2.1, false), E);
        assertEquals(-0.3, c.indexerOverride(2.1), E);
        assertTrue(Double.isNaN(c.indexerOverride(2.4)));
        assertTrue(c.takeDisagreeEvent());
    }

    @Test
    public void packDisagreeTakesTheLargerAndStopsIntake() {
        G407Counter c = new G407Counter();
        c.onCountEdge(0);
        c.onPackReading(1.0, 2);                                       // a merged pair: pack says 2
        assertEquals(2, c.held());
        assertTrue(c.takeDisagreeEvent());
        assertTrue(c.packAgrees());                                    // held now equals the pack reading
        c.onPackReading(2.0, 1);                                       // pack lower: keep 2, stop intake
        assertEquals(2, c.held());
        assertFalse(c.packAgrees());
        assertEquals(0.0, c.rollerPower(3.0, true), E);
        c.onPackReading(3.0, 2);
        assertTrue(c.packAgrees());
        assertEquals(0.4, c.rollerPower(3.0, true), E);
    }

    @Test
    public void unconfirmedPackReadingAsksForAnotherCheck() {
        G407Counter c = new G407Counter();
        c.setHeld(4);
        c.onPackReading(1.0, 5);                                      // eject
        assertTrue(c.packCheckWanted());
        c.onShot();
        c.onShot();
        assertEquals(0.0, c.rollerPower(2.0, true), E);               // still locked out ...
        assertTrue(c.packCheckWanted());                              // ... but a check is pending
        c.onPackReading(2.1, 2);
        assertFalse(c.packCheckWanted());
        assertEquals(0.4, c.rollerPower(2.2, true), E);
    }

    @Test
    public void shotsCountDown() {
        G407Counter c = new G407Counter();
        c.setHeld(2);
        c.onShot();
        c.onShot();
        c.onShot();
        assertEquals(0, c.held());
        assertEquals(3, c.shots());
        c.reset(1);
        assertEquals(1, c.held());
        assertEquals(0, c.shots());
    }
}
