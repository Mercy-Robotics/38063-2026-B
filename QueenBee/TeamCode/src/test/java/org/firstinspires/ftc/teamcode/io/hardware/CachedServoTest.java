package org.firstinspires.ftc.teamcode.io.hardware;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;

import org.firstinspires.ftc.teamcode.core.Faults;
import org.firstinspires.ftc.teamcode.core.TxCounter;
import org.firstinspires.ftc.teamcode.io.OutputCache;
import org.firstinspires.ftc.teamcode.io.SlowWriteQueue;
import org.junit.Before;
import org.junit.Test;

/** TEST-PLAN.md 4.5 {@code CachedServoTest}; ARCHITECTURE.md 5.6. */
public class CachedServoTest {
    private TxCounter tx;
    private OutputCache cache;
    private SlowWriteQueue slow;
    private Fakes.Servo dev;
    private CachedServo servo;
    private long loop = 1;

    @Before
    public void setUp() {
        tx = new TxCounter();
        cache = new OutputCache(tx, 8);
        slow = new SlowWriteQueue(tx, (k, d, a, v) -> servo.slowWrite(k, a, v));
        dev = new Fakes.Servo();
        servo = new CachedServo(dev, "hood", OutputCache.HUB_CH, true, cache, new Faults(), slow);
    }

    private void step(double pos) {
        tx.beginLoop();
        cache.beginLoop(loop++);
        servo.setPosition(pos);
    }

    @Test
    public void theServoThresholdIsFinerThanTheMotorOne() {
        step(0.5);
        step(0.5009);
        assertEquals(1, dev.positions.size());
        step(0.5021);
        assertEquals(2, dev.positions.size());
    }

    @Test
    public void positionsAreClampedAndNanIsNeverSent() {
        step(1.4);
        step(Double.NaN);
        step(-0.2);
        assertEquals(2, dev.positions.size());
        assertEquals(1.0, dev.positions.get(0), 0.0);
        assertEquals(0.0, dev.positions.get(1), 0.0);
    }

    @Test
    public void theDirectionIsSetAtBuild() {
        assertEquals(true, dev.reversed);
    }

    @Test
    public void quarantineSkipsAndCounts() {
        cache.setQuarantined(OutputCache.HUB_CH, true);
        step(0.3);
        assertEquals(0, dev.positions.size());
        assertEquals(1, cache.skipped(servo.channel));
    }

    @Test
    public void aThrownWriteIsCaughtAndCounted() {
        dev.throwOnWrite = true;
        step(0.3);
        assertEquals(1, servo.faultCount());
        assertFalse(servo.connected());
    }

    @Test
    public void neitherSetupNorRecoveryEnablesPwm() {
        // An enable re-drives the pulse the hub still holds, so an uncommanded servo could move in INIT (review R2,
        // finding 4). The first set enables the output inside the SDK [VERIFY FL-01].
        servo.queueSetup();
        servo.queueRecovery();
        assertEquals(0, slow.pending());
        slow.beginLoop();
        slow.runOne();
        assertEquals(0, dev.pwmEnables);
    }

    @Test
    public void aMissingServoIsANoOp() {
        CachedServo none = new CachedServo(null, "escapement", OutputCache.HUB_CH, false, cache, new Faults(), slow);
        none.setPosition(0.4);
        none.queueSetup();
        assertEquals(0, slow.pending());
        assertEquals(0, tx.txTotal());
    }
}
