package org.firstinspires.ftc.teamcode.io.hardware;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.List;

import org.firstinspires.ftc.teamcode.core.Faults;
import org.firstinspires.ftc.teamcode.core.TxCounter;
import org.firstinspires.ftc.teamcode.io.OutputCache;
import org.firstinspires.ftc.teamcode.io.ShovelOutputs;
import org.firstinspires.ftc.teamcode.io.SlowWriteQueue;
import org.junit.Before;
import org.junit.Test;

/**
 * M5-PLAN.md 3.3 and G19 (SHOVEL-SPEC-v2 8.1, F6; R203) [VERIFY SHOVEL-v2]: the shovel's limp output on the robot. The
 * first limp loop turns each servo's PWM off once through the slow-write queue and sends no position; a limp shovel stays
 * limp on the safe default; the next commanded position goes out at once and turns the PWM on again (an enable replaces a
 * disable still waiting). FLOWER only, never a floor scoop.
 */
public class ShovelIOHardwareTest {
    /** A servo that records positions and every PWM change, in order. */
    static final class PwmServo implements Dev.Servo {
        final List<Double> positions = new ArrayList<>();
        final List<Boolean> pwm = new ArrayList<>();

        @Override
        public void setPosition(double position) {
            positions.add(position);
        }

        @Override
        public void setReversed(boolean reverse) {
        }

        @Override
        public void setPwmEnabled(boolean enabled) {
            pwm.add(enabled);
        }
    }

    private TxCounter tx;
    private OutputCache cache;
    private SlowWriteQueue slow;
    private PwmServo dev;
    private CachedServo servo;
    private ShovelIOHardware io;
    private long loop = 1;

    @Before
    public void setUp() {
        tx = new TxCounter();
        cache = new OutputCache(tx, 8);
        slow = new SlowWriteQueue(tx, (k, d, a, v) -> servo.slowWrite(k, a, v));
        dev = new PwmServo();
        servo = new CachedServo(dev, "shovel", OutputCache.HUB_EH, false, cache, new Faults(), slow);
        io = new ShovelIOHardware(servo, null, null, null, 1, new HardwareLoop(() -> 0L));
    }

    /** One loop: apply, then let the queue run its one slow write. */
    private void step(ShovelOutputs out) {
        tx.beginLoop();
        cache.beginLoop(loop++);
        slow.beginLoop();
        io.applyOutputs(out);
        slow.runOne();
    }

    private static ShovelOutputs cmd(double pos) {
        ShovelOutputs o = new ShovelOutputs();
        o.commanded = true;
        o.positionCmd = pos;
        return o;
    }

    private static ShovelOutputs limp() {
        ShovelOutputs o = new ShovelOutputs();
        o.pwmEnabled = false;
        return o;
    }

    @Test
    public void limpTurnsThePwmOffOnceAndSendsNoPosition() {
        step(cmd(0.4));
        assertEquals(1, dev.positions.size());
        ShovelOutputs l = limp();
        l.commanded = true; // even a commanded position is not sent while limp
        l.positionCmd = 0.9;
        step(l);
        step(l);
        step(l);
        assertEquals("no position while limp", 1, dev.positions.size());
        assertEquals("one PWM disable, through the slow-write queue", 1, dev.pwm.size());
        assertFalse(dev.pwm.get(0));
        assertTrue(io.limp());
    }

    @Test
    public void theSafeDefaultKeepsALimpShovelLimp() {
        step(cmd(0.4));
        step(limp());
        ShovelOutputs safe = new ShovelOutputs();
        safe.safe();
        step(safe);
        step(safe);
        assertTrue(io.limp());
        assertEquals(1, dev.positions.size());
        assertEquals(1, dev.pwm.size());
    }

    @Test
    public void theNextCommandEndsLimpAndGoesOutAtOnce() {
        step(cmd(0.4));
        step(limp());
        step(cmd(0.4)); // the same position as before the limp: still sent (the channel is dirty)
        assertFalse(io.limp());
        assertEquals(2, dev.positions.size());
        assertEquals(0.4, dev.positions.get(1), 0.0);
        assertEquals(2, dev.pwm.size());
        assertTrue("the PWM is enabled again", dev.pwm.get(1));
    }

    @Test
    public void anEnableReplacesADisableStillWaiting() {
        step(cmd(0.4));
        // Limp and command again before the queue runs: the waiting disable becomes an enable, never a late cut.
        tx.beginLoop();
        cache.beginLoop(loop++);
        slow.beginLoop();
        io.applyOutputs(limp());
        io.applyOutputs(cmd(0.6));
        assertEquals(1, slow.pending());
        slow.runOne();
        assertEquals(1, dev.pwm.size());
        assertTrue(dev.pwm.get(0));
        assertFalse(io.limp());
    }

    @Test
    public void aMissingServoQueuesNothing() {
        CachedServo none = new CachedServo(null, "shovel2", OutputCache.HUB_EH, false, cache, new Faults(), slow);
        ShovelIOHardware missing = new ShovelIOHardware(none, null, null, null, 1, new HardwareLoop(() -> 0L));
        missing.applyOutputs(limp());
        assertEquals(0, slow.pending());
    }
}
