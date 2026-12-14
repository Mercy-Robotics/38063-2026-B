package org.firstinspires.ftc.teamcode.io;

import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.logging.LogRecord;

/**
 * OpMode phase, kind, and alliance (ARCHITECTURE.md 6.2), plus the start-pose seed request (ARCHITECTURE.md 2 rule 5,
 * 15: everything a decision uses enters as a logged input). Nothing moves while {@code phase} is INIT
 * (ARCHITECTURE.md 5.1).
 * <p>
 * The seed fields are not read from a device: {@code Robot} copies the last {@code Robot.seedPose} request into them at
 * step 3 (after {@code MatchIO}), step 4 logs them, and step 5 applies a request once, when {@code seedSeq} changes. A
 * replay reads them from the log like every other input, so a robot log replays with no setup hook.
 */
public final class MatchInputs {
    /** OpMode phase. */
    public enum Phase { INIT, RUNNING, STOPPED }

    /** OpMode kind. */
    public enum Kind { AUTO, TELEOP, PIT, TUNING }

    private static final Phase[] PHASE_VALUES = Phase.values();
    private static final Kind[] KIND_VALUES = Kind.values();
    private static final Alliance[] ALLIANCE_VALUES = Alliance.values();

    /** INIT until START, RUNNING after, STOPPED once stop was asked. */
    public Phase phase = Phase.INIT;
    /** START was pressed. */
    public boolean started;
    /** Stop was asked. */
    public boolean stopRequested;
    /** Which program runs. */
    public Kind opModeKind = Kind.TELEOP;
    /** The alliance the OpMode runs for (the shell's chooser; RED until it says otherwise). */
    public Alliance alliance = Alliance.RED;
    /** The start-pose seed request number: 0 = none; each {@code Robot.seedPose} call adds one. */
    public int seedSeq;
    /** The requested field pose (Pedro frame, m, m, rad) of request {@link #seedSeq}. */
    public double seedXM;
    public double seedYM;
    public double seedHeadingRad;

    /** Writes every field in the fixed order. */
    public void write(LogRecord r) {
        r.putEnum(phase);
        r.putBool(started);
        r.putBool(stopRequested);
        r.putEnum(opModeKind);
        r.putEnum(alliance);
        r.putInt(seedSeq);
        r.putDouble(seedXM);
        r.putDouble(seedYM);
        r.putDouble(seedHeadingRad);
    }

    /** Reads every field in the order {@link #write} wrote them. */
    public void read(LogRecord r) {
        phase = orDefault(r.getEnum(PHASE_VALUES), Phase.INIT);
        started = r.getBool();
        stopRequested = r.getBool();
        opModeKind = orDefault(r.getEnum(KIND_VALUES), Kind.TELEOP);
        alliance = orDefault(r.getEnum(ALLIANCE_VALUES), Alliance.RED);
        seedSeq = r.getInt();
        seedXM = r.getDouble();
        seedYM = r.getDouble();
        seedHeadingRad = r.getDouble();
    }

    private static <E> E orDefault(E v, E d) {
        return v == null ? d : v;
    }
}
