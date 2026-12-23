package org.firstinspires.ftc.teamcode.io.hardware;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.util.Arrays;

import org.junit.Before;
import org.junit.Test;

import org.firstinspires.ftc.teamcode.core.TxKind;
import org.firstinspires.ftc.teamcode.io.OdometryInputs;
import org.firstinspires.ftc.teamcode.io.OdometryOutputs;

/** One read per loop, every request one slow write, CRC only at firmware 3 or newer, and a thrown read never throws. */
public class OdometryIOHardwareTest extends HardwareTestBase {
    private final Fakes.Pinpoint dev = new Fakes.Pinpoint();
    private final OdometryIOHardware odo = new OdometryIOHardware(dev, loop, tx, faults, slow);
    private final OdometryInputs in = new OdometryInputs();
    private final OdometryOutputs out = new OdometryOutputs();

    @Before
    public void setUp() {
        target = odo;
    }

    private void steps(int n) {
        for (int i = 0; i < n; i++) {
            step();
        }
    }

    /** One robot loop: read, write, one slow write. */
    private void step() {
        tx.beginLoop();
        loop.loopIndex++;
        clock.nowNs += 10_000_000L;
        odo.updateInputs(in);
        slow.beginLoop();
        odo.applyOutputs(out);
        slow.runOne();
        out.safe(); // every request is a one-loop flag
    }

    @Test
    public void oneReadPerLoopFillsEveryField() {
        dev.x = 12;
        dev.y = -4;
        dev.h = 0.5;
        dev.ex = 100;
        dev.ey = -50;
        steps(5);
        assertEquals(5, dev.updates);
        assertEquals("the version is read once", 1, dev.versionReads);
        assertEquals(3, in.deviceVersion);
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
    public void aThrowingVersionReadIsRetriedPacedAndCapped() {
        dev.throwOnVersion = true;
        steps(OdometryIOHardware.VERSION_RETRY_LOOPS);
        assertEquals("one try per retry period", 1, dev.versionReads);
        steps(40 * OdometryIOHardware.VERSION_RETRY_LOOPS);
        assertEquals(OdometryIOHardware.MAX_VERSION_TRIES, dev.versionReads);
        assertEquals(0, in.deviceVersion);
    }

    @Test
    public void aZeroVersionIsNoAnswerSoCrcIsNotLockedOut() {
        dev.version = 0; // a Pinpoint still booting: the failed REV I2C read returns zeros, no throw
        steps(3 * OdometryIOHardware.VERSION_RETRY_LOOPS);
        assertEquals(0, in.deviceVersion);
        assertEquals(3, dev.versionReads);
        dev.version = 3;
        steps(OdometryIOHardware.VERSION_RETRY_LOOPS);
        assertEquals(3, in.deviceVersion);
        int reads = dev.versionReads;
        steps(3 * OdometryIOHardware.VERSION_RETRY_LOOPS);
        assertEquals("an answered version is not read again", reads, dev.versionReads);
        out.requestCrc = true;
        steps(2);
        assertEquals(1, dev.crc);
        assertTrue(in.crcOn);
    }

    @Test
    public void noRequestMeansNoWriteEver() {
        steps(200);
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
        steps(3);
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
    }

    @Test
    public void readbackFillsTheInputs() {
        out.requestWriteSettings = true;
        out.settingsXOffsetMm = -84;
        out.settingsYOffsetMm = -195;
        steps(4);
        out.requestReadback = true;
        steps(2);
        assertTrue(in.readbackValid);
        assertEquals(-84, in.readbackXOffsetMm, 0.0);
        assertEquals(-195, in.readbackYOffsetMm, 0.0);
    }

    @Test
    public void crcOnlyAtFirmwareThreeOrNewer() {
        dev.version = 2;
        step();
        out.requestCrc = true;
        steps(2);
        assertEquals(0, dev.crc);
        assertFalse(in.crcOn);
        assertEquals("never even tried", 0, faults.count(odo.id()));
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
    public void aMissingPinpointIsDisconnectedAndSilent() {
        OdometryIOHardware none = new OdometryIOHardware(null, loop, tx, faults, slow);
        out.requestResetPosAndImu = true;
        none.updateInputs(in);
        none.applyOutputs(out);
        assertFalse(in.connected);
        assertEquals(0, slow.pending());
    }

    @Test
    public void resetCountCountsLandedResetsAndRecalibrations() {
        step();
        assertEquals(0, in.resetCount);
        out.requestResetPosAndImu = true;
        steps(3);
        assertEquals(1, dev.resets);
        assertEquals(1, in.resetCount);
        out.requestRecalibrateImu = true;
        steps(3);
        assertEquals(1, dev.recalibrations);
        assertEquals(2, in.resetCount);
        steps(5);
        assertEquals("only landed writes count", 2, in.resetCount);
    }

    @Test
    public void aThrownResetIsNotCounted() {
        step();
        dev.throwOnZero = true;
        out.requestResetPosAndImu = true;
        steps(2);
        out.requestRecalibrateImu = true;
        steps(3);
        assertEquals(0, in.resetCount);
        assertEquals("the thrown writes are faults", 2, faults.count(odo.id()));
    }
}
