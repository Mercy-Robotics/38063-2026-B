package org.firstinspires.ftc.teamcode.localization;

import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.io.OdometryInputs;
import org.firstinspires.ftc.teamcode.io.OdometryOutputs;

/**
 * Pinpoint settings, read-back, CRC, and the restart watch, over one-loop request pulses (the IO acts on the rising edge
 * and sends one write per loop).
 * <ol>
 *   <li>Write the settings, let them land, then read back the two pod offsets. Two wrong read-backs in a row are one failed
 *       try (one failed I2C read returns 0); too many failed tries refuse arming, because a lost strafe direction or offset
 *       slides the robot sideways.</li>
 *   <li>Ask for CRC error detection once the firmware is new enough.</li>
 *   <li>Once configured, a drop from READY that the gyro zero does not explain schedules a read-back; two wrong ones are a
 *       restart, and the settings are written again.</li>
 * </ol>
 */
public final class PinpointSetup {
    /** Settings write and read-back tries before the config fails. */
    int maxTries = 3;

    /** Loops after a write request before the read-back: four settings writes, one per loop, plus margin. */
    public static final int WRITE_SETTLE_LOOPS = 6;
    /** Loops a read-back may take before it counts as a wrong one (about 0.5 s). */
    public static final int READBACK_TIMEOUT_LOOPS = 25;
    /** A read-back offset within this of the written one matches (mm; the device stores a float). */
    public static final double OFFSET_MATCH_MM = 0.5;
    /** The oldest firmware with the CRC check; older ones throw on it. */
    public static final int CRC_MIN_FIRMWARE = 3;
    public static final int CRC_TRIES = 3;
    public static final int CRC_RETRY_LOOPS = 25;

    /** Where the setup stands. */
    public enum Phase { IDLE, WRITING, VERIFYING, CONFIGURED, FAILED }

    /** The settings to write (the Pinpoint's own units: mm and ticks per mm). */
    public static final class Settings {
        /** How far LEFT of the tracking point the forward (X) pod is (mm, goBILDA convention). */
        public final double xOffsetMm;
        /** How far FORWARD of the tracking point the strafe (Y) pod is (mm). */
        public final double yOffsetMm;
        /** Pod resolution (ticks per mm); 0 or less writes goBILDA's 4-bar pod preset. */
        public final double ticksPerMm;
        public final boolean xReversed;
        public final boolean yReversed;
        /** Yaw scalar (1.0 = none). */
        public final double yawScalar;

        public Settings(double xOffsetMm, double yOffsetMm, double ticksPerMm, boolean xReversed, boolean yReversed,
                        double yawScalar) {
            this.xOffsetMm = xOffsetMm;
            this.yOffsetMm = yOffsetMm;
            this.ticksPerMm = ticksPerMm;
            this.xReversed = xReversed;
            this.yReversed = yReversed;
            this.yawScalar = yawScalar;
        }

        /**
         * The CAD-fed offsets (VERIFY with the spin test), the 4-bar pod preset, both pods forward (VERIFY the directions
         * on the robot), and no yaw scalar.
         */
        public static Settings fromConfig() {
            return new Settings(QbConfig.Odometry.X_POD_OFFSET_M * 1000.0, QbConfig.Odometry.Y_POD_OFFSET_M * 1000.0,
                    0.0, false, false, 1.0);
        }
    }

    /** One loop's result, filled in place. */
    public static final class Out {
        /** Failed write tries so far. */
        public int tries;
        /** The settings never read back right: AUTO does not arm. Latched until {@link #restart()}. */
        public boolean configFailed;
        /** This loop: an unexplained drop from READY scheduled a read-back. */
        public boolean restartSuspectEvent;
        /** This loop: a restart was confirmed; the settings go again. */
        public boolean restartedEvent;
        /** Restarts seen this OpMode. */
        public int restarts;
    }

    private final Out out = new Out();
    private final Settings settings;

    private Phase phase = Phase.IDLE;
    private int tries;
    private int wrongReads;
    private boolean watchRead;
    private long phaseLoop;
    private long requestLoop;
    private boolean configFailed;
    private boolean configured;
    private int restarts;

    private boolean pulseWrite;
    private boolean pulseReadback;
    private boolean pulseCrc;
    /** A read-back waits one loop when the last loop already pulsed one (the IO acts on the rising edge only). */
    private boolean pendingReadback;
    private boolean lastPulseReadback;
    private int crcTries;
    private long lastCrcLoop = Long.MIN_VALUE / 2;
    private int firmwareSeen;

    private OdometryInputs.Status lastStatus = OdometryInputs.Status.NOT_READY;

    public PinpointSetup() {
        this(Settings.fromConfig());
    }

    public PinpointSetup(Settings settings) {
        this.settings = settings;
    }

    /** A new OpMode (or a new INIT): start over from the write. */
    public void restart() {
        phase = Phase.IDLE;
        tries = 0;
        wrongReads = 0;
        watchRead = false;
        configFailed = false;
        configured = false;
        restarts = 0;
        crcTries = 0;
        lastCrcLoop = Long.MIN_VALUE / 2;
        firmwareSeen = 0;
        pendingReadback = false;
        lastPulseReadback = false;
        lastStatus = OdometryInputs.Status.NOT_READY;
    }

    public Out out() {
        return out;
    }

    /**
     * One loop: judges the read-back, steps the setup, and sets this loop's request pulses on {@code req}. A restart is
     * passed to {@code gyro}, whose own zero in flight explains a status drop.
     */
    public void process(OdometryInputs odo, GyroGuard gyro, LoopContext ctx, OdometryOutputs req, LocSignals sig) {
        long loop = ctx.loopIndex;
        out.restartSuspectEvent = false;
        out.restartedEvent = false;
        pulseWrite = false;
        pulseReadback = false;
        pulseCrc = false;

        if (odo.deviceVersion > 0 && firmwareSeen == 0) {
            firmwareSeen = odo.deviceVersion;
            sig.raise(LocSignals.EVT_PINPOINT_FW);
        }

        switch (phase) {
            case IDLE:
                write(loop);
                break;
            case WRITING:
                if (loop - phaseLoop >= WRITE_SETTLE_LOOPS) {
                    readback(loop);
                }
                break;
            case VERIFYING:
                verify(odo, loop, sig);
                break;
            case CONFIGURED:
                watch(odo, gyro.zeroInProgress(), loop, sig);
                break;
            default:
                break;
        }
        if (pendingReadback && !lastPulseReadback) {
            pendingReadback = false;
            pulseReadback = true;
            requestLoop = loop;
        }
        crc(odo, loop);
        lastStatus = odo.status;
        lastPulseReadback = pulseReadback;

        req.requestWriteSettings = pulseWrite;
        if (pulseWrite) {
            req.settingsXOffsetMm = settings.xOffsetMm;
            req.settingsYOffsetMm = settings.yOffsetMm;
            req.settingsTicksPerMm = settings.ticksPerMm;
            req.settingsXReversed = settings.xReversed;
            req.settingsYReversed = settings.yReversed;
            req.settingsYawScalar = settings.yawScalar;
        }
        req.requestReadback = pulseReadback;
        req.requestCrc = pulseCrc;

        out.tries = tries;
        out.configFailed = configFailed;
        out.restarts = restarts;
        sig.pinpointConfigured = configured;
        if (out.restartedEvent) {
            sig.raise(LocSignals.EVT_PINPOINT_RESTARTED);
            gyro.pinpointRestarted();
        }
    }

    /** The INIT line, for example {@code Pinpoint fw 3, CRC on}. */
    public void statusLine(OdometryInputs odo, StringBuilder sb) {
        sb.append("Pinpoint fw ");
        if (odo.deviceVersion > 0) {
            sb.append(odo.deviceVersion);
        } else {
            sb.append('?');
        }
        sb.append(", CRC ").append(odo.crcOn ? "on" : "off");
        switch (odo.status) {
            case FAULT_X_POD_NOT_DETECTED:
            case FAULT_Y_POD_NOT_DETECTED:
            case FAULT_NO_PODS_DETECTED:
            case FAULT_IMU_RUNAWAY:
                sb.append(", ").append(odo.status.name()).append(": check the Pinpoint's pod cables, then re-INIT");
                break;
            default:
                break;
        }
        if (configFailed) {
            sb.append(", PINPOINT_CONFIG_FAILED: check the Pinpoint cable, then re-INIT");
        } else if (!configured) {
            sb.append(", settings ").append(tries == 0 ? "sending" : "sent again");
        } else if (restarts > 0) {
            sb.append(", PINPOINT RESTARTED: settings sent again");
        }
    }

    public Phase phase() {
        return phase;
    }

    public boolean configFailed() {
        return configFailed;
    }

    private void write(long loop) {
        pulseWrite = true;
        phase = Phase.WRITING;
        phaseLoop = loop;
        wrongReads = 0;
    }

    private void readback(long loop) {
        pendingReadback = true;
        phase = Phase.VERIFYING;
        requestLoop = loop;
    }

    private void verify(OdometryInputs odo, long loop, LocSignals sig) {
        if (pendingReadback) {
            return;
        }
        boolean answered = loop > requestLoop && odo.readbackValid;
        boolean timedOut = loop - requestLoop >= READBACK_TIMEOUT_LOOPS;
        if (!answered && !timedOut) {
            return;
        }
        if (answered && matches(odo)) {
            wrongReads = 0;
            watchRead = false;
            configured = true;
            phase = Phase.CONFIGURED;
            return;
        }
        wrongReads++;
        if (wrongReads < 2) {
            readback(loop); // read a second time before a mismatch counts
            return;
        }
        wrongReads = 0;
        if (watchRead) {
            // The restart watch: two wrong read-backs after an unexplained status change.
            watchRead = false;
            restarts++;
            configured = false;
            tries = 0;
            out.restartedEvent = true;
            write(loop);
            return;
        }
        tries++;
        if (tries >= maxTries) {
            configFailed = true;
            configured = false;
            phase = Phase.FAILED;
            sig.raise(LocSignals.EVT_PINPOINT_CONFIG_FAILED);
            return;
        }
        write(loop);
    }

    private void watch(OdometryInputs odo, boolean zeroExpected, long loop, LocSignals sig) {
        boolean dropped = lastStatus == OdometryInputs.Status.READY
                && (odo.status == OdometryInputs.Status.NOT_READY || odo.status == OdometryInputs.Status.CALIBRATING);
        if (dropped && !zeroExpected) {
            out.restartSuspectEvent = true;
            sig.raise(LocSignals.EVT_PINPOINT_RESTART_SUSPECT);
            watchRead = true;
            readback(loop);
        }
    }

    private void crc(OdometryInputs odo, long loop) {
        if (odo.crcOn || odo.deviceVersion < CRC_MIN_FIRMWARE || crcTries >= CRC_TRIES
                || loop - lastCrcLoop < CRC_RETRY_LOOPS || pulseWrite) {
            return;
        }
        pulseCrc = true;
        crcTries++;
        lastCrcLoop = loop;
    }

    private boolean matches(OdometryInputs odo) {
        return Math.abs(odo.readbackXOffsetMm - settings.xOffsetMm) <= OFFSET_MATCH_MM
                && Math.abs(odo.readbackYOffsetMm - settings.yOffsetMm) <= OFFSET_MATCH_MM;
    }
}
