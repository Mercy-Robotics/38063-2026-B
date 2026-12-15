package org.firstinspires.ftc.teamcode.localization;

import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.io.OdometryInputs;
import org.firstinspires.ftc.teamcode.io.OdometryOutputs;

/**
 * Pinpoint settings, read-back, CRC, and the restart watch (LOCALIZATION.md 6.6.2; AUTO-SPIN.md 4.1 patches 01 and 03,
 * causes C2 and C3). Plain logic over {@link OdometryOutputs} requests and the {@link OdometryInputs} read-back; the device
 * calls live only in {@code io/hardware/OdometryIOHardware} ({@code NoStrayGyroZeroTest}), which sends each request on its
 * rising edge through the {@code SlowWriteQueue}, one write per loop. So every request here is a one-loop pulse.
 * <ol>
 *   <li><b>Write</b> the settings (pod offsets, resolution, directions, yaw scalar), then wait {@link #WRITE_SETTLE_LOOPS}
 *       loops for the four queued writes to land.</li>
 *   <li><b>Read back</b> the two offsets. A mismatch is read a second time before it counts (a failed REV I2C read returns
 *       0, AUTO-SPIN.md 8.1); two wrong read-backs in a row are one failed try, and the settings are written again. After
 *       {@code Loc.PINPOINT_CONFIG_TRIES} (3) failed tries: {@link Out#configFailed} ({@code PINPOINT_CONFIG_FAILED}, WARNING; arming refused,
 *       because a lost strafe direction or offset slides the robot sideways). A read-back that does not come within
 *       {@link #READBACK_TIMEOUT_LOOPS} counts as a wrong one.</li>
 *   <li><b>CRC</b>: once {@code deviceVersion} reads 3 or newer, ask for CRC error detection (firmware 1 and 2 throw on it;
 *       {@code OdometryIOHardware} refuses too), at most {@link #CRC_TRIES} times, {@link #CRC_RETRY_LOOPS} apart. A failed
 *       CRC then shows as {@code FAULT_BAD_READ}, which {@link OdometryGuard} refuses.</li>
 *   <li><b>Restart watch</b> (INIT and runtime, once configured): a READY to NOT_READY or CALIBRATING change that the gyro
 *       zero did not explain ({@code zeroExpected}) only schedules a read-back ({@link Out#restartSuspectEvent}: it may be
 *       one failed read, AUTO-SPIN.md 8.2). Two wrong read-backs in a row are a restart ({@link Out#restartedEvent},
 *       {@code PINPOINT_RESTARTED}): the settings are written again; in INIT {@code GyroGuard} re-zeros once still
 *       ({@link GyroGuard#pinpointRestarted}); at runtime the heading is SUSPECT (6.6.7, FUSION).</li>
 * </ol>
 * The INIT line: {@code Pinpoint fw N, CRC on} ({@link #statusLine}). Pure Java, no allocation after construction.
 */
public final class PinpointSetup {
    /** Loops after a write request before the read-back (the four settings writes, one per loop, plus margin). */
    public static final int WRITE_SETTLE_LOOPS = 6;
    /** Loops a read-back may take before it counts as a wrong one (about 0.5 s at 50 Hz) [est]. */
    public static final int READBACK_TIMEOUT_LOOPS = 25;
    /** A read-back offset within this of the written one matches (mm; the device stores a float) [est]. */
    public static final double OFFSET_MATCH_MM = 0.5;
    /** The oldest firmware with the CRC check (GoBildaPinpointDriver.java:617-619). */
    public static final int CRC_MIN_FIRMWARE = 3;
    /** CRC requests before giving up, and the loops between two. */
    public static final int CRC_TRIES = 3;
    public static final int CRC_RETRY_LOOPS = 25;

    /** Where the setup stands. */
    public enum Phase {
        /** Nothing sent yet. */
        IDLE,
        /** Settings requested; waiting for the queued writes. */
        WRITING,
        /** A read-back is out. */
        VERIFYING,
        /** The offsets read back right. */
        CONFIGURED,
        /** Every try read back wrong: {@code PINPOINT_CONFIG_FAILED}. */
        FAILED
    }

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
        /** Yaw scalar (1.0 = none; LOCALIZATION.md 6.4 [B]). */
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
         * The CAD-fed offsets ({@code QbConfig.Odometry}, [VERIFY] until the CAD approval and the spin test), the 4-bar pod
         * preset, both pods forward [VERIFY directions on the robot], and no yaw scalar ({@code PINPOINT_YAW_SCALAR} is
         * [B], Robot Check).
         */
        public static Settings fromConfig() {
            return new Settings(QbConfig.Odometry.X_POD_OFFSET_M * 1000.0, QbConfig.Odometry.Y_POD_OFFSET_M * 1000.0,
                    0.0, false, false, 1.0);
        }
    }

    /** One loop's result, filled in place. */
    public static final class Out {
        public Phase phase = Phase.IDLE;
        /** Failed write tries so far (0 to {@code Loc.PINPOINT_CONFIG_TRIES}). */
        public int tries;
        /** {@code PINPOINT_CONFIG_FAILED}: AUTO does not arm (6.6.2). Latched until {@link #restart()}. */
        public boolean configFailed;
        /** The settings read back right at least once this OpMode, and no restart since. */
        public boolean configured;
        /** This loop: the config just failed ({@code PINPOINT_CONFIG_FAILED} event). */
        public boolean configFailedEvent;
        /** This loop: an unexplained READY to NOT_READY change scheduled a read-back ({@code PINPOINT_RESTART_SUSPECT}). */
        public boolean restartSuspectEvent;
        /** This loop: two wrong read-backs after a suspect change ({@code PINPOINT_RESTARTED}); the settings go again. */
        public boolean restartedEvent;
        /** This loop: the firmware version was first read ({@code PINPOINT_FW}). */
        public boolean firmwareEvent;
        /** Firmware version as read (0 = not yet). */
        public int firmware;
        /** CRC error detection is on. */
        public boolean crcOn;
        /** Restarts seen this OpMode. */
        public int restarts;
    }

    private final Out out = new Out();
    private final Settings settings;
    private final TuningView view;
    private final int slotTries;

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

    /** The setup with the CAD-fed settings. */
    public PinpointSetup(TuningView view) {
        this(view, Settings.fromConfig());
    }

    public PinpointSetup(TuningView view, Settings settings) {
        this.view = view;
        this.settings = settings;
        slotTries = OdometryGuard.slot(view, "Loc.PINPOINT_CONFIG_TRIES");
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

    /** This setup's result (filled in place by {@link #process}). */
    public Out out() {
        return out;
    }

    /**
     * One loop with the gyro guard: its zero in flight explains a status drop, and a restart is passed to it (in INIT it
     * re-zeros once still; after START the heading becomes SUSPECT, 6.6.7).
     */
    public void process(OdometryInputs odo, GyroGuard gyro, LoopContext ctx, OdometryOutputs req, LocSignals sig) {
        process(odo, gyro != null && gyro.zeroInProgress(), ctx, req, sig);
        if (gyro != null && out.restartedEvent) {
            gyro.pinpointRestarted();
        }
    }

    /**
     * One loop: judges the read-back, steps the setup, sets this loop's request pulses on {@code req} (the settings values
     * ride with the write request), and writes {@code sig.pinpointConfigured} and the Pinpoint events.
     *
     * @param odo          this loop's logged Pinpoint inputs
     * @param zeroExpected {@code GyroGuard} asked for a zero that is still running (a NOT_READY or CALIBRATING it explains)
     * @param ctx          this loop's time
     * @param req          the Pinpoint request outputs: only this class's flags and settings values are written
     * @param sig          the guards' signals for this loop (may be null in a bare test)
     */
    public void process(OdometryInputs odo, boolean zeroExpected, LoopContext ctx, OdometryOutputs req,
                        LocSignals sig) {
        long loop = ctx.loopIndex;
        out.configFailedEvent = false;
        out.restartSuspectEvent = false;
        out.restartedEvent = false;
        out.firmwareEvent = false;
        pulseWrite = false;
        pulseReadback = false;
        pulseCrc = false;

        if (odo.deviceVersion > 0 && firmwareSeen == 0) {
            firmwareSeen = odo.deviceVersion;
            out.firmwareEvent = true;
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
                verify(odo, loop, out);
                break;
            case CONFIGURED:
                watch(odo, zeroExpected, loop, out);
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

        out.phase = phase;
        out.tries = tries;
        out.configFailed = configFailed;
        out.configured = configured;
        out.firmware = odo.deviceVersion;
        out.crcOn = odo.crcOn;
        out.restarts = restarts;
        if (sig != null) {
            sig.pinpointConfigured = configured;
            if (out.configFailedEvent) {
                sig.raise(LocSignals.EVT_PINPOINT_CONFIG_FAILED);
            }
            if (out.restartSuspectEvent) {
                sig.raise(LocSignals.EVT_PINPOINT_RESTART_SUSPECT);
            }
            if (out.restartedEvent) {
                sig.raise(LocSignals.EVT_PINPOINT_RESTARTED);
            }
            if (out.firmwareEvent) {
                sig.raise(LocSignals.EVT_PINPOINT_FW);
            }
        }
    }

    /** {@code Pinpoint fw N, CRC on} (or {@code fw ?} until read), plus the setup state when it is not configured. */
    public void statusLine(OdometryInputs odo, StringBuilder sb) {
        sb.append("Pinpoint fw ");
        if (odo.deviceVersion > 0) {
            sb.append(odo.deviceVersion);
        } else {
            sb.append('?');
        }
        sb.append(", CRC ").append(odo.crcOn ? "on" : "off");
        if (configFailed) {
            sb.append(", PINPOINT_CONFIG_FAILED: check the Pinpoint cable, then re-INIT");
        } else if (!configured) {
            sb.append(", settings ").append(tries == 0 ? "sending" : "sent again");
        } else if (restarts > 0) {
            sb.append(", PINPOINT RESTARTED: settings sent again");
        }
    }

    /** The current phase. */
    public Phase phase() {
        return phase;
    }

    /** {@code PINPOINT_CONFIG_FAILED} (latched until {@link #restart()}). */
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

    private void verify(OdometryInputs odo, long loop, Out out) {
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
            // The restart watch: two wrong read-backs after an unexplained status change are a restart.
            watchRead = false;
            restarts++;
            configured = false;
            tries = 0;
            out.restartedEvent = true;
            write(loop);
            return;
        }
        tries++;
        if (tries >= Math.max(1, OdometryGuard.count(view, slotTries))) {
            configFailed = true;
            configured = false;
            phase = Phase.FAILED;
            out.configFailedEvent = true;
            return;
        }
        write(loop);
    }

    private void watch(OdometryInputs odo, boolean zeroExpected, long loop, Out out) {
        boolean dropped = lastStatus == OdometryInputs.Status.READY
                && (odo.status == OdometryInputs.Status.NOT_READY || odo.status == OdometryInputs.Status.CALIBRATING);
        if (dropped && !zeroExpected) {
            out.restartSuspectEvent = true;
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
