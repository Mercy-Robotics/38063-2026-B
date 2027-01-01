package org.firstinspires.ftc.teamcode.io.hardware;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Before;
import org.junit.Test;

import org.firstinspires.ftc.teamcode.io.OutputCache;
import org.firstinspires.ftc.teamcode.io.ShovelOutputs;

/** The limp shovel [VERIFY SHOVEL-v2]: PWM off once, no position while limp, and the next command goes out at once. */
public class ShovelIOHardwareTest extends HardwareTestBase {
    private final Fakes.Servo dev = new Fakes.Servo();
    private final CachedServo servo = new CachedServo(dev, "shovel", OutputCache.HUB_EH, false, cache, faults, slow);
    private final ShovelIOHardware io = new ShovelIOHardware(servo, null, null, null, 1, loop);

    @Before
    public void setUp() {
        target = servo;
    }

    /** One loop: apply, then let the queue run its one slow write. */
    private void step(ShovelOutputs out) {
        nextLoop();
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
    public void aPositionOrderDuringAHubDropoutTurnsThePwmOnAtRecovery() {
        step(cmd(0.4));
        step(limp());
        assertEquals(1, dev.pwm.size());
        loop.ehOk = false;
        cache.setQuarantined(OutputCache.HUB_EH, true);
        step(cmd(0.6));
        assertEquals("nothing reaches a hub that is gone", 1, dev.pwm.size());
        loop.ehOk = true;
        cache.setQuarantined(OutputCache.HUB_EH, false);
        step(cmd(0.6));
        step(cmd(0.6));
        assertEquals("sent once at recovery", 2, dev.pwm.size());
        assertTrue(dev.pwm.get(1));
    }

    @Test
    public void aLimpOrderDuringAHubDropoutGoesOutAtRecovery() {
        step(cmd(0.4));
        loop.ehOk = false;
        cache.setQuarantined(OutputCache.HUB_EH, true);
        step(limp());
        assertEquals("nothing reaches a hub that is gone", 0, dev.pwm.size());
        loop.ehOk = true;
        cache.setQuarantined(OutputCache.HUB_EH, false);
        step(limp());
        step(limp());
        assertEquals("sent once at recovery", 1, dev.pwm.size());
        assertFalse(dev.pwm.get(0));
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
        nextLoop();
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
        CachedServo none = new CachedServo(null, "shovel2", OutputCache.HUB_EH, false, cache, faults, slow);
        ShovelIOHardware missing = new ShovelIOHardware(none, null, null, null, 1, loop);
        missing.applyOutputs(limp());
        assertEquals(0, slow.pending());
    }
}
