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
    public void shootingNeedsAHealthyLocalization() {
        assertNull(ShootInterlock.localizationReason(true, true, true, false, 0.5, 2.0));
        assertNull(ShootInterlock.localizationReason(true, true, true, true, 30, 2.0));   // driving: may move
        // follower missing: here() falls back to the start pose (moved = 0) - must still be refused
        assertTrue(ShootInterlock.localizationReason(false, true, true, false, 0.0, 2.0).contains("follower"));
        assertTrue(ShootInterlock.localizationReason(true, false, true, false, 0.0, 2.0).contains("Pinpoint"));
        assertTrue(ShootInterlock.localizationReason(true, true, false, false, 0.0, 2.0).contains("not a number"));
        assertTrue(ShootInterlock.localizationReason(true, true, true, false, 3.0, 2.0).contains("start pose"));
        assertTrue(ShootInterlock.localizationReason(true, true, true, false, Double.NaN, 2.0) != null);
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
