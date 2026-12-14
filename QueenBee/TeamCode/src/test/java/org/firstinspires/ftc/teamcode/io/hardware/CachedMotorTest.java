package org.firstinspires.ftc.teamcode.io.hardware;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.core.Faults;
import org.firstinspires.ftc.teamcode.core.TxCounter;
import org.firstinspires.ftc.teamcode.core.TxKind;
import org.firstinspires.ftc.teamcode.io.OutputCache;
import org.firstinspires.ftc.teamcode.io.SlowWriteQueue;
import org.junit.Before;
import org.junit.Test;

/** TEST-PLAN.md 4.5 {@code CachedMotorTest}; ARCHITECTURE.md 5.6. */
public class CachedMotorTest {
    private TxCounter tx;
    private Faults faults;
    private OutputCache cache;
    private SlowWriteQueue slow;
    private Fakes.Motor dev;
    private CachedMotor motor;
    private long loop;

    @Before
    public void setUp() {
        tx = new TxCounter();
        faults = new Faults();
        cache = new OutputCache(tx, 8);
        slow = new SlowWriteQueue(tx, (k, d, a, v) -> motor.slowWrite(k, a, v));
        dev = new Fakes.Motor();
        motor = new CachedMotor(dev, "flywheel", OutputCache.HUB_EH, true, false, 6.0, cache, faults, slow);
        loop = 1;
    }

    private void step(double power) {
        tx.beginLoop();
        cache.beginLoop(loop++);
        motor.setPower(power);
    }

    @Test
    public void theDirectionIsSetOnceAtBuildWithNoTransaction() {
        assertTrue(dev.reversed);
        assertEquals(0, tx.txTotal());
    }

    @Test
    public void aChangeUnderTheThresholdIsSkipped() {
        step(0.5);
        step(0.503);
        step(0.504);
        assertEquals(1, dev.powers.size());
        step(0.51);
        assertEquals(2, dev.powers.size());
        assertEquals(0.51, dev.powers.get(1), 0.0);
    }

    @Test
    public void anExactZeroIsSentTheSameLoop() {
        step(0.004);
        step(0.0);
        assertEquals(2, dev.powers.size());
        assertEquals(0.0, dev.powers.get(1), 0.0);
    }

    @Test
    public void eachSendCountsOneWrite() {
        step(0.5);
        assertEquals(1, tx.txOf(TxKind.WRITE));
        step(0.5);
        assertEquals(0, tx.txOf(TxKind.WRITE));
    }

    @Test
    public void theKeepAliveResendsAnUnchangedValue() {
        for (int i = 0; i < OutputCache.KEEP_ALIVE_PERIOD; i++) {
            step(0.3);
        }
        assertEquals("first send plus the keep-alive on loop 5", 2, dev.powers.size());
    }

    @Test
    public void aQuarantinedHubSendsNothingAndCountsEachSkip() {
        step(0.2);
        cache.setQuarantined(OutputCache.HUB_EH, true);
        step(0.8);
        step(0.9);
        assertEquals(1, dev.powers.size());
        assertEquals(2, cache.skipped(motor.channel));
    }

    @Test
    public void aThrownWriteCountsAFaultAndRetriesNextLoop() {
        dev.throwOnWrite = true;
        step(0.5);
        assertEquals(1, motor.faultCount());
        assertFalse(motor.connected());
        dev.throwOnWrite = false;
        step(0.5);
        assertEquals("dirty after the throw, so the same value goes again", 1, dev.powers.size());
        assertTrue(motor.connected());
    }

    @Test
    public void aMissingMotorIsANoOp() {
        CachedMotor none = new CachedMotor(null, "lift", OutputCache.HUB_EH, false, true, 6.0, cache, faults, slow);
        tx.beginLoop();
        none.setPower(0.7);
        none.queueSetup();
        assertEquals(0, tx.txTotal());
        assertFalse(none.connected());
    }

    @Test
    public void setupGoesThroughTheSlowQueueOnePerLoop() {
        motor.queueSetup();
        assertEquals(2, slow.pending());
        slow.beginLoop();
        slow.runOne();
        assertEquals(1, dev.runWithoutEncoder);
        assertEquals(Boolean.FALSE, dev.brake);
        assertTrue(Double.isNaN(dev.alertA));
        slow.beginLoop();
        slow.runOne();
        assertEquals(6.0, dev.alertA, 0.0);
    }

    @Test
    public void aBrakeChangeIsOneSlowWriteOnlyWhenItChanges() {
        motor.setBrake(false);
        assertEquals(0, slow.pending());
        motor.setBrake(true);
        assertEquals(1, slow.pending());
        slow.beginLoop();
        slow.runOne();
        assertEquals(Boolean.TRUE, dev.brake);
        assertEquals(0, dev.runWithoutEncoder);
    }

    @Test
    public void aDirtyMarkResendsTheSameValue() {
        step(0.4);
        motor.markDirty();
        step(0.4);
        assertEquals(2, dev.powers.size());
    }
}
