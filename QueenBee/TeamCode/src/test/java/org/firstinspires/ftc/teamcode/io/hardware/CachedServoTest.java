package org.firstinspires.ftc.teamcode.io.hardware;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.util.Arrays;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.io.OutputCache;

/** What the servos do differently from {@link CachedMotorTest}'s motor. */
public class CachedServoTest extends HardwareTestBase {
    private final Fakes.Servo dev = new Fakes.Servo();
    private final CachedServo servo = new CachedServo(dev, "hood", OutputCache.HUB_CH, true, cache, faults, slow);
    private final Fakes.CrServo crDev = new Fakes.CrServo();
    private final CachedCrServo cr = new CachedCrServo(crDev, "turretA", OutputCache.HUB_CH, false, cache, faults, slow);

    private void positions(double... commands) {
        for (double c : commands) {
            nextLoop();
            servo.setPosition(c);
        }
    }

    private void powers(double... commands) {
        for (double c : commands) {
            nextLoop();
            cr.setPower(c);
        }
    }

    @Test
    public void theServoThresholdIsFinerThanTheMotorOne() {
        positions(0.5, 0.5009, 0.5021);
        assertEquals(Arrays.asList(0.5, 0.5021), dev.positions);
        powers(0.5, 0.504, 0.51);
        assertEquals(Arrays.asList(0.5, 0.51), crDev.powers);
    }

    @Test
    public void positionsAreClampedAndNanIsNeverSent() {
        positions(1.4, Double.NaN, -0.2);
        assertEquals(Arrays.asList(1.0, 0.0), dev.positions);
    }

    @Test
    public void crPowersAreClampedAndNonFiniteOnesStop() {
        powers(2.0, Double.POSITIVE_INFINITY, 0.8, Double.NaN);
        assertEquals("it never keeps the last power", Arrays.asList(1.0, 0.0, 0.8, 0.0), crDev.powers);
        assertEquals(2, cr.faultCount());
    }

    @Test
    public void theDirectionIsSetAtBuild() {
        assertTrue(dev.reversed);
    }

    @Test
    public void aThrownWriteIsCaughtAndRetriedNextLoop() {
        dev.throwOnWrite = true;
        crDev.throwOnWrite = true;
        positions(0.3);
        powers(0.2);
        assertEquals(1, servo.faultCount());
        assertEquals(1, cr.faultCount());
        assertFalse(servo.connected());
        dev.throwOnWrite = false;
        crDev.throwOnWrite = false;
        positions(0.3);
        powers(0.2);
        assertEquals(Arrays.asList(0.3), dev.positions);
        assertEquals(Arrays.asList(0.2), crDev.powers);
    }

    @Test
    public void aQuarantinedHubSendsNothing() {
        cache.setQuarantined(OutputCache.HUB_CH, true);
        positions(0.3);
        powers(0.2);
        assertTrue(dev.positions.isEmpty());
        assertTrue(crDev.powers.isEmpty());
    }

    @Test
    public void aMissingServoIsANoOp() {
        CachedServo none = new CachedServo(null, "escapement", OutputCache.HUB_CH, false, cache, faults, slow);
        none.setPosition(0.4);
        none.queueSetup();
        assertEquals(0, slow.pending());
        assertEquals(0, tx.txTotal());
    }

    /** An enable re-drives the pulse the hub still holds, so an uncommanded servo could move in INIT. */
    @Test
    public void setupNeverEnablesPwm() {
        servo.queueSetup();
        cr.queueSetup();
        assertEquals(0, slow.pending());
    }
}
