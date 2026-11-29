package org.firstinspires.ftc.teamcode.lr1.logic;

import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class ShootInterlockTest {

    @Test
    public void allPresentZeroedAndHealthyMayShoot() {
        assertNull(ShootInterlock.reason(true, true, true, true, true, true, null, null, null));
    }

    @Test
    public void missingIndexerOrBlockerBlocksShooting() {
        assertTrue(ShootInterlock.reason(true, true, false, true, true, true, null, null, null).contains("indexer"));
        String r = ShootInterlock.reason(false, false, true, true, true, true, null, null, null);
        assertTrue(r.contains("blocker") && r.contains("kicker"));
    }

    @Test
    public void unzeroedTurretOrAnyFaultBlocksShooting() {
        assertTrue(ShootInterlock.reason(true, true, true, true, true, false, null, null, null).contains("zeroed"));
        assertTrue(ShootInterlock.reason(true, true, true, true, true, true, "TURRET ENC", null, null)
                .contains("TURRET ENC"));
        assertTrue(ShootInterlock.reason(true, true, true, true, true, true, null, "SHOOTER: x", null)
                .contains("SHOOTER"));
        assertTrue(ShootInterlock.reason(true, true, true, true, true, true, null, null, "INDEXER JAM")
                .contains("INDEXER"));
    }
}
