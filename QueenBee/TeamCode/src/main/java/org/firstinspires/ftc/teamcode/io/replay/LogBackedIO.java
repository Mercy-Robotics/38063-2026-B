package org.firstinspires.ftc.teamcode.io.replay;

import org.firstinspires.ftc.teamcode.logging.LogRecord;

/**
 * The shared part of every log-backed IO (ARCHITECTURE.md 6.3, M1-PLAN.md 6.1): inputs come from the current replay loop's
 * logged record for the IO's group; outputs are recorded, never sent, so {@code ReplayHarness} can compare them with the
 * logged outputs bit for bit. Each subclass is named for its IO ({@code TurretIOReplay} for {@code TurretIO}).
 * No allocation per loop.
 */
public abstract class LogBackedIO {
    private final ReplayParts parts;
    private final int inputGroup;
    private final int outputGroup;
    private final LogRecord in = new LogRecord();
    private final LogRecord out = new LogRecord();
    private long outputsRecorded;
    private long inputsMissing;

    /**
     * @param parts the replay world this IO belongs to
     * @param inputGroup the group name of its inputs ({@code null} when it has none)
     * @param outputGroup the group name of its outputs ({@code null} when it has none)
     */
    protected LogBackedIO(ReplayParts parts, String inputGroup, String outputGroup) {
        this.parts = parts;
        this.inputGroup = inputGroup == null ? -1 : parts.schema().inputGroupIndex(inputGroup);
        this.outputGroup = outputGroup == null ? -1 : parts.schema().outputGroupIndex(outputGroup);
        if (inputGroup != null && this.inputGroup < 0) {
            throw new IllegalArgumentException("no input group " + inputGroup + " in the log schema");
        }
        if (outputGroup != null && this.outputGroup < 0) {
            throw new IllegalArgumentException("no output group " + outputGroup + " in the log schema");
        }
    }

    /**
     * Loads this loop's logged input record and returns it ready to read, or null when the log never wrote the group (the
     * Inputs object is then left as it was).
     */
    protected final LogRecord loggedInput() {
        byte[] b = parts.currentInput(inputGroup);
        if (b == null) {
            inputsMissing++;
            return null;
        }
        in.load(b, 0, b.length);
        return in;
    }

    /** Starts recording this loop's outputs (write the Outputs object into it, then call {@link #endOutput()}). */
    protected final LogRecord beginOutput() {
        out.clear();
        return out;
    }

    protected final void endOutput() {
        out.flip();
        outputsRecorded++;
        parts.outputRecorded(outputGroup, out);
    }

    /** The last outputs this IO was given, as a record ready to read (empty before the first). */
    public final LogRecord lastOutput() {
        return out;
    }

    public final long outputsRecorded() {
        return outputsRecorded;
    }

    /** Loops where the log had no record for this IO's inputs. */
    public final long inputsMissing() {
        return inputsMissing;
    }

    public final int inputGroup() {
        return inputGroup;
    }

    public final int outputGroup() {
        return outputGroup;
    }
}
