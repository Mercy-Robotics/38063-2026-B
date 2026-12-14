package org.firstinspires.ftc.teamcode.io.hardware;

import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.logging.LogWriterThread;

/**
 * The Robot Controller log as the input log's text channel (ARCHITECTURE.md 15, M1 LOG handoff): the {@code QB-AUTO}
 * lines {@link LogWriterThread} queues are written with {@code RobotLog.ii} on the writer thread, never on
 * the loop thread. {@code logging} is pure, so the SDK call lives here. A thrown SDK call is swallowed (the binary log
 * is the record; this channel is a convenience for people reading the Robot Controller log).
 */
public final class RobotLogText implements LogWriterThread.TextChannel {
    /** The one instance (stateless). */
    public static final RobotLogText INSTANCE = new RobotLogText();

    private RobotLogText() {
    }

    @Override
    public void line(String tag, String text) {
        try {
            RobotLog.ii(tag, "%s", text); // never use the text as a format string
        } catch (Throwable ignored) {
            // the Robot Controller log is optional; never fail the writer thread over it
        }
    }
}
