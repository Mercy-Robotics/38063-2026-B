package org.firstinspires.ftc.teamcode.io.hardware;

import static org.junit.Assert.assertEquals;

import org.firstinspires.ftc.teamcode.core.Faults;
import org.firstinspires.ftc.teamcode.core.TxCounter;
import org.firstinspires.ftc.teamcode.io.OutputCache;
import org.firstinspires.ftc.teamcode.io.SlowWriteQueue;
import org.junit.Before;
import org.junit.Test;

/** TEST-PLAN.md 4.5 {@code CachedCrServoTest}; ARCHITECTURE.md 5.6. */
public class CachedCrServoTest {
    private TxCounter tx;
    private OutputCache cache;
    private SlowWriteQueue slow;
    private Fakes.CrServo dev;
    private CachedCrServo servo;
    private long loop = 1;

    @Before
    public void setUp() {
        tx = new TxCounter();
        cache = new OutputCache(tx, 8);
        slow = new SlowWriteQueue(tx, (k, d, a, v) -> servo.slowWrite(k, a, v));
        dev = new Fakes.CrServo();
        servo = new CachedCrServo(dev, "turretA", OutputCache.HUB_CH, false, cache, new Faults(), slow);
    }

    private void step(double power) {
        tx.beginLoop();
        cache.beginLoop(loop++);
        servo.setPower(power);
    }

    @Test
    public void powerUsesTheMotorThresholdAndClamp() {
        step(0.5);
        step(0.504);
        step(2.0);
        assertEquals(2, dev.powers.size());
        assertEquals(1.0, dev.powers.get(1), 0.0);
    }

    @Test
    public void anExactZeroStopsTheSameLoop() {
        step(0.003);
        step(0.0);
        assertEquals(0.0, dev.powers.get(dev.powers.size() - 1), 0.0);
        assertEquals(2, dev.powers.size());
    }

    @Test
    public void aThrownWriteIsCaughtAndRetried() {
        dev.throwOnWrite = true;
        step(0.2);
        dev.throwOnWrite = false;
        step(0.2);
        assertEquals(1, servo.faultCount());
        assertEquals(1, dev.powers.size());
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
}
