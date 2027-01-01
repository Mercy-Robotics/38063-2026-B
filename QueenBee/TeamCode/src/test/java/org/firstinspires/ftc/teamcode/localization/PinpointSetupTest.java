package org.firstinspires.ftc.teamcode.localization;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.io.OdometryInputs;
import org.firstinspires.ftc.teamcode.io.OdometryOutputs;
import org.junit.Before;
import org.junit.Test;

/** The settings read-back twice, three tries, CRC at firmware 3 or newer, and the restart watch. */
public class PinpointSetupTest {
    private SpinFixtures.Trace t;
    private PinpointSetup setup;
    private GyroGuard gyro;
    private int failedEvents;
    private int suspectEvents;
    private int restartedEvents;
    private boolean lastWrite;
    private boolean lastReadback;
    private boolean lastCrc;

    @Before
    public void setUp() {
        t = new SpinFixtures.Trace();
        setup = new PinpointSetup();
        gyro = new GyroGuard();
    }

    private void loop() {
        t.step();
        process();
        if (t.sig.raised(LocSignals.EVT_PINPOINT_CONFIG_FAILED)) {
            failedEvents++;
        }
        if (t.sig.raised(LocSignals.EVT_PINPOINT_RESTART_SUSPECT)) {
            suspectEvents++;
        }
        if (t.sig.raised(LocSignals.EVT_PINPOINT_RESTARTED)) {
            restartedEvents++;
        }
        // every request is a one-loop pulse: the IO acts on the rising edge only
        assertFalse("write held", lastWrite && t.req.requestWriteSettings);
        assertFalse("read-back held", lastReadback && t.req.requestReadback);
        assertFalse("CRC held", lastCrc && t.req.requestCrc);
        assertFalse("PinpointSetup never zeros", t.req.requestResetPosAndImu || t.req.requestRecalibrateImu);
        lastWrite = t.req.requestWriteSettings;
        lastReadback = t.req.requestReadback;
        lastCrc = t.req.requestCrc;
    }

    private void process() {
        setup.process(t.odo, gyro, t.ctx, t.req, t.sig);
    }

    private void loops(int n) {
        for (int i = 0; i < n; i++) {
            loop();
        }
    }

    private String line() {
        StringBuilder sb = new StringBuilder();
        setup.statusLine(t.odo, sb);
        return sb.toString();
    }

    @Test
    public void theSettingsAreWrittenReadBackAndConfigured() {
        t.step();
        process();
        assertTrue("the first loop writes", t.req.requestWriteSettings);
        PinpointSetup.Settings s = PinpointSetup.Settings.fromConfig();
        assertEquals("the CAD-fed offsets ride with the request", QbConfig.Odometry.X_POD_OFFSET_M * 1000.0,
                t.req.settingsXOffsetMm, 1e-9);
        assertEquals(s.yOffsetMm, t.req.settingsYOffsetMm, 1e-9);
        assertEquals(1.0, t.req.settingsYawScalar, 0.0);
        loops(15);
        assertEquals(PinpointSetup.Phase.CONFIGURED, setup.phase());
        assertTrue(t.sig.pinpointConfigured);
        assertEquals(1, t.settingsWrites);
        assertEquals(1, t.readbacks);
        assertEquals(0, setup.out().tries);
    }

    @Test
    public void aLostPodIsNamedInInit() {
        loops(15);
        t.odo.status = OdometryInputs.Status.READY;
        assertFalse(line(), line().contains("FAULT"));
        t.odo.status = OdometryInputs.Status.FAULT_X_POD_NOT_DETECTED;
        assertTrue(line(), line().contains("FAULT_X_POD_NOT_DETECTED: check the Pinpoint's pod cables"));
    }

    @Test
    public void aMismatchIsReadASecondTimeBeforeItCounts() {
        t.badReadbacks = 1; // one failed I2C read returns 0
        loops(30);
        assertEquals(PinpointSetup.Phase.CONFIGURED, setup.phase());
        assertEquals(2, t.readbacks);
        assertEquals("one bad read is not a failed try", 1, t.settingsWrites);
        assertEquals(0, setup.out().tries);
    }

    @Test
    public void threeWriteTriesThenConfigFailed() {
        t.badReadbacks = 1000;
        loops(200);
        assertEquals(PinpointSetup.Phase.FAILED, setup.phase());
        assertTrue(setup.configFailed());
        assertTrue(setup.out().configFailed);
        assertFalse(t.sig.pinpointConfigured);
        assertEquals(3, t.settingsWrites);
        assertEquals("two read-backs per try", 6, t.readbacks);
        assertEquals(1, failedEvents);
        assertTrue(line(), line().contains("PINPOINT_CONFIG_FAILED"));
        loops(200);
        assertEquals("latched: nothing more is sent", 3, t.settingsWrites);
        setup.restart();
        t.badReadbacks = 0;
        loops(30);
        assertEquals(PinpointSetup.Phase.CONFIGURED, setup.phase());
    }

    @Test
    public void aSilentReadBackCountsAsWrong() {
        t.readbackSilent = true;
        loops(400);
        assertEquals(PinpointSetup.Phase.FAILED, setup.phase());
        assertEquals(3, t.settingsWrites);
    }

    @Test
    public void theTryCountIsUsed() {
        setup = new PinpointSetup();
        setup.maxTries = 1;
        t.badReadbacks = 1000;
        loops(100);
        assertEquals(PinpointSetup.Phase.FAILED, setup.phase());
        assertEquals(1, t.settingsWrites);
    }

    @Test
    public void crcIsRequestedOnlyAtFirmwareThreeOrNewer() {
        t.odo.deviceVersion = 2;
        loops(200);
        assertEquals(0, t.crcRequests);
        assertEquals("Pinpoint fw 2, CRC off", line());
        assertTrue(t.sig.pinpointConfigured);

        t = new SpinFixtures.Trace();
        setup = new PinpointSetup();
        t.odo.deviceVersion = 3;
        loops(200);
        assertEquals(1, t.crcRequests);
        assertTrue(t.odo.crcOn);
        assertEquals("Pinpoint fw 3, CRC on", line());
    }

    @Test
    public void theFirmwareIsReportedOnce() {
        t.odo.deviceVersion = 0;
        loops(3);
        assertEquals("Pinpoint fw ?, CRC off, settings sending", line());
        t.odo.deviceVersion = 3;
        t.step();
        process();
        assertTrue(t.sig.raised(LocSignals.EVT_PINPOINT_FW));
            loop();
        assertFalse(t.sig.raised(LocSignals.EVT_PINPOINT_FW));
    }

    @Test
    public void oneReadyToNotReadyChangeOnlySchedulesAReadBack() {
        loops(30);
        assertEquals(PinpointSetup.Phase.CONFIGURED, setup.phase());
        int reads = t.readbacks;
        t.step();
        t.odo.status = OdometryInputs.Status.NOT_READY; // one failed read, or a real restart
        process();
        assertTrue(setup.out().restartSuspectEvent);
        assertTrue(t.sig.raised(LocSignals.EVT_PINPOINT_RESTART_SUSPECT));
        t.odo.status = OdometryInputs.Status.READY;
        loops(30);
        assertEquals(reads + 1, t.readbacks);
        assertEquals("the settings were still there: no re-write", 1, t.settingsWrites);
        assertEquals(0, restartedEvents);
        assertEquals(PinpointSetup.Phase.CONFIGURED, setup.phase());
    }

    @Test
    public void twoWrongReadBacksAreARestartAndTheSettingsGoAgain() {
        loops(30);
        // the device restarted: its settings are gone, and its status dropped once
        t.deviceXOffsetMm = 0.0;
        t.deviceYOffsetMm = 0.0;
        t.step();
        t.odo.status = OdometryInputs.Status.NOT_READY;
        process();
        t.odo.status = OdometryInputs.Status.READY;
        loops(40);
        assertEquals(1, restartedEvents);
        assertEquals(1, setup.out().restarts);
        assertEquals(2, t.settingsWrites);
        assertEquals(PinpointSetup.Phase.CONFIGURED, setup.phase());
        assertTrue(t.sig.pinpointConfigured);
        assertEquals(QbConfig.Odometry.X_POD_OFFSET_M * 1000.0, t.deviceXOffsetMm, 1e-9);
        assertTrue(line(), line().endsWith("PINPOINT RESTARTED: settings sent again"));
    }

    @Test
    public void aRestartIsPassedToTheGyroGuard() {
        loops(30);
        gyro.start();
        t.deviceXOffsetMm = 0.0;
        t.step();
        t.odo.status = OdometryInputs.Status.NOT_READY;
        process();
        t.odo.status = OdometryInputs.Status.READY;
        boolean suspect = false;
        for (int i = 0; i < 40; i++) {
            t.step();
        process();
            gyro.process(t.odo, t.imu, true, true, t.ctx, t.req, t.sig);
            suspect |= t.sig.headingSuspect;
        }
        assertTrue("after START a restart makes the heading SUSPECT", suspect);
    }

    @Test
    public void aDropTheGyroZeroExplainsIsNoSuspect() {
        loops(30);
        t.step();
        t.odo.status = OdometryInputs.Status.CALIBRATING;
        gyro.disabled = true; // zeroes at the confirm
        gyro.initConfirm();
        gyro.process(t.odo, t.imu, true, true, t.ctx, new OdometryOutputs(), t.sig);
        assertTrue(gyro.zeroInProgress());
        process();
        assertFalse(setup.out().restartSuspectEvent);
        t.odo.status = OdometryInputs.Status.READY;
        loops(10);
        assertEquals(0, suspectEvents);
    }
}
