package org.firstinspires.ftc.teamcode.io.hardware;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.util.Arrays;

import org.firstinspires.ftc.teamcode.core.Faults;
import org.firstinspires.ftc.teamcode.core.TxCounter;
import org.firstinspires.ftc.teamcode.core.TxKind;
import org.firstinspires.ftc.teamcode.io.OdometryInputs;
import org.firstinspires.ftc.teamcode.io.OdometryOutputs;
import org.firstinspires.ftc.teamcode.io.SlowWriteQueue;
import org.junit.Before;
import org.junit.Test;

/**
 * M1-PLAN.md section 4 {@code OdometryIOHardwareTest}; LOCALIZATION.md 6.1, 6.6; AUTO-SPIN.md 6.1: one read per loop,
 * the version read once, every request through the slow queue one write per loop, CRC only at firmware 3 or newer, a
 * thrown read sets {@code connected} false and never throws.
 */
public class OdometryIOHardwareTest {
    private Fakes.FakeClock clock;
    private TxCounter tx;
    private Faults faults;
    private SlowWriteQueue slow;
    private Fakes.Pinpoint dev;
    private OdometryIOHardware odo;
    private HardwareLoop loop;
    private final OdometryInputs in = new OdometryInputs();
    private final OdometryOutputs out = new OdometryOutputs();

    @Before
    public void setUp() {
        clock = new Fakes.FakeClock();
        tx = new TxCounter();
        faults = new Faults();
        slow = new SlowWriteQueue(tx, (k, d, a, v) -> odo.slowWrite(k, a, v));
        dev = new Fakes.Pinpoint();
        loop = new HardwareLoop(clock);
        odo = new OdometryIOHardware(dev, loop, tx, faults, slow);
    }

    /** One robot loop as {@code Robot} runs it: read, logic (here: the caller's request), write, one slow write. */
    private void step() {
        tx.beginLoop();
        loop.loopIndex++;
        clock.nowNs += 10_000_000L;
        odo.updateInputs(in);
        slow.beginLoop();
        odo.applyOutputs(out);
        slow.runOne();
        out.safe(); // Robot's safe defaults at the next step 9: every request is a one-loop flag
    }

    @Test
    public void oneReadPerLoopFillsEveryField() {
        dev.x = 12;
        dev.y = -4;
        dev.h = 0.5;
        dev.ex = 100;
        dev.ey = -50;
        for (int i = 0; i < 5; i++) {
            step();
        }
        assertEquals(5, dev.updates);
        assertTrue(in.connected);
        assertEquals(OdometryInputs.Status.READY, in.status);
        assertEquals(12, in.xMm, 0.0);
        assertEquals(-4, in.yMm, 0.0);
        assertEquals(0.5, in.headingRad, 0.0);
        assertEquals(100, in.xPodTicks);
        assertEquals(-50, in.yPodTicks);
        assertEquals(1500, in.deviceHz, 0.0);
    }

    @Test
    public void theReadIsTimedIntoReadNs() {
        clock.stepNs = 1_000_000L;
        step();
        assertEquals("one clock step between the two stamps", 1_000_000L, in.readNs);
        assertTrue(in.sampleNs > 0);
    }

    @Test
    public void theVersionIsReadOnce() {
        for (int i = 0; i < 10; i++) {
            step();
        }
        assertEquals(1, dev.versionReads);
        assertEquals(3, in.deviceVersion);
    }

    @Test
    public void aThrowingVersionReadIsRetriedPacedAndCapped() {
        dev.throwOnVersion = true;
        for (int i = 0; i < OdometryIOHardware.VERSION_RETRY_LOOPS; i++) {
            step();
        }
        assertEquals("one try per retry period", 1, dev.versionReads);
        for (int i = 0; i < 40 * OdometryIOHardware.VERSION_RETRY_LOOPS; i++) {
            step();
        }
        assertEquals(OdometryIOHardware.MAX_VERSION_TRIES, dev.versionReads);
        assertEquals(0, in.deviceVersion);
    }

    @Test
    public void aZeroVersionIsNoAnswerSoCrcIsNotLockedOut() {
        dev.version = 0; // a Pinpoint still booting: the failed REV I2C read returns zeros, no throw (AUTO-SPIN 8.1)
        for (int i = 0; i < 3 * OdometryIOHardware.VERSION_RETRY_LOOPS; i++) {
            step();
        }
        assertEquals(0, in.deviceVersion);
        assertEquals(3, dev.versionReads);
        dev.version = 3;
        for (int i = 0; i < OdometryIOHardware.VERSION_RETRY_LOOPS; i++) {
            step();
        }
        assertEquals(3, in.deviceVersion);
        int reads = dev.versionReads;
        for (int i = 0; i < 3 * OdometryIOHardware.VERSION_RETRY_LOOPS; i++) {
            step();
        }
        assertEquals("an answered version is not read again", reads, dev.versionReads);
        out.requestCrc = true;
        step();
        step();
        assertEquals(1, dev.crc);
        assertTrue(in.crcOn);
    }

    @Test
    public void noRequestMeansNoWriteEver() {
        for (int i = 0; i < 200; i++) {
            step();
        }
        assertTrue(dev.writes.isEmpty());
        assertEquals(0, tx.txCumulative(TxKind.SLOW_WRITE));
    }

    @Test
    public void settingsGoOutOneWritePerLoop() {
        out.requestWriteSettings = true;
        out.settingsXOffsetMm = -84;
        out.settingsYOffsetMm = -195;
        step();
        assertEquals(Arrays.asList("offsets"), dev.writes);
        step();
        step();
        step();
        assertEquals(Arrays.asList("offsets", "fourBar", "directions", "yawScalar"), dev.writes);
        step();
        assertEquals(4, dev.writes.size());
        assertEquals(-84, dev.xOff, 0.0);
    }

    @Test
    public void aHeldRequestActsOnce() {
        for (int i = 0; i < 20; i++) {
            out.requestResetPosAndImu = true;
            step();
        }
        assertEquals(1, dev.resets);
        assertEquals(1, odo.resets());
    }

    @Test
    public void readbackFillsTheInputs() {
        out.requestWriteSettings = true;
        out.settingsXOffsetMm = -84;
        out.settingsYOffsetMm = -195;
        for (int i = 0; i < 4; i++) {
            step();
        }
        out.requestReadback = true;
        step();
        step();
        assertTrue(in.readbackValid);
        assertEquals(-84, in.readbackXOffsetMm, 0.0);
        assertEquals(-195, in.readbackYOffsetMm, 0.0);
    }

    @Test
    public void crcOnlyAtFirmwareThreeOrNewer() {
        dev.version = 2;
        step();
        out.requestCrc = true;
        step();
        step();
        assertEquals(0, dev.crc);
        assertFalse(in.crcOn);
        assertEquals("never even tried", 0, faults.count(odo.id()));
    }

    @Test
    public void crcAtFirmwareThree() {
        step();
        out.requestCrc = true;
        step();
        step();
        assertEquals(1, dev.crc);
        assertTrue(in.crcOn);
    }

    @Test
    public void aThrownReadSetsDisconnectedAndNeverThrows() {
        step();
        dev.throwOnUpdate = true;
        step();
        assertFalse(in.connected);
        assertEquals(OdometryInputs.Status.NOT_READY, in.status);
        assertEquals(1, faults.count(odo.id()));
        dev.throwOnUpdate = false;
        step();
        assertTrue(in.connected);
    }

    @Test
    public void resetAndRecalibrateAreSeparateOneShots() {
        out.requestResetPosAndImu = true;
        out.requestRecalibrateImu = true;
        step();
        step();
        step();
        assertEquals(1, dev.resets);
        assertEquals(1, dev.recalibrations);
    }

    @Test
    public void aMissingPinpointIsDisconnectedAndSilent() {
        OdometryIOHardware none = new OdometryIOHardware(null, new HardwareLoop(clock), tx, faults, slow);
        out.requestResetPosAndImu = true;
        none.updateInputs(in);
        none.applyOutputs(out);
        assertFalse(in.connected);
        assertEquals(0, slow.pending());
    }

    @Test
    public void resetCountCountsLandedResetsAndRecalibrations() {
        // M3 G4: OdometryInputs.resetCount counts reset and recalibrate writes that returned, reported from the next read.
        step();
        assertEquals(0, in.resetCount);
        out.requestResetPosAndImu = true;
        step();
        step(); // the write lands in the slow queue of the loop it was requested in, or the next
        step();
        assertEquals(1, dev.resets);
        assertEquals(1, in.resetCount);
        out.requestRecalibrateImu = true;
        step();
        step();
        step();
        assertEquals(1, dev.recalibrations);
        assertEquals(2, in.resetCount);
        for (int i = 0; i < 5; i++) {
            step();
        }
        assertEquals("only landed writes count", 2, in.resetCount);
    }

    @Test
    public void aThrownResetIsNotCounted() {
        final Fakes.Pinpoint real = dev;
        Dev.Pinpoint throwing = (Dev.Pinpoint) java.lang.reflect.Proxy.newProxyInstance(
                Dev.Pinpoint.class.getClassLoader(), new Class<?>[]{Dev.Pinpoint.class}, (proxy, m, args) -> {
                    if (m.getName().equals("resetPosAndImu") || m.getName().equals("recalibrateImu")) {
                        throw new RuntimeException("i2c failed");
                    }
                    try {
                        return m.invoke(real, args);
                    } catch (java.lang.reflect.InvocationTargetException e) {
                        throw e.getCause();
                    }
                });
        final OdometryIOHardware[] holder = new OdometryIOHardware[1];
        SlowWriteQueue q2 = new SlowWriteQueue(tx, (k, d, a, v) -> holder[0].slowWrite(k, a, v));
        OdometryIOHardware odo3 = new OdometryIOHardware(throwing, loop, tx, faults, q2);
        holder[0] = odo3;
        OdometryInputs in3 = new OdometryInputs();
        for (int i = 0; i < 6; i++) {
            tx.beginLoop();
            loop.loopIndex++;
            clock.nowNs += 10_000_000L;
            odo3.updateInputs(in3);
            q2.beginLoop();
            out.requestResetPosAndImu = i == 1;
            out.requestRecalibrateImu = i == 2;
            odo3.applyOutputs(out);
            q2.runOne();
        }
        assertEquals(0, in3.resetCount);
        assertTrue("the thrown writes are faults", faults.count(odo3.id()) >= 2);
    }
}
