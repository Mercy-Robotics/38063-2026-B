package org.firstinspires.ftc.teamcode.auto.routes;

import org.firstinspires.ftc.teamcode.core.PortedFrom;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.game.FieldPoints;
import org.firstinspires.ftc.teamcode.math.Pose2;

import java.util.Locale;

/**
 * One immutable AUTO step, written in the RED frame; {@link AutoRoute#forAlliance} makes BLUE by a half turn
 * ({@link Alliance#fromRed}), as in the team route library. Pure Java (no FTC or Pedro imports).
 */
@PortedFrom("skeleton:logic/auto/Step.java")
public final class Step {
    private final StepKind kind;
    private final Pose2 pose;
    private final IntakeSource source;
    private final int count;
    private final double seconds;
    private final boolean up;
    private final double maxPower;
    private final String note;
    /** SHOOT: shots after which the AUTO tip model says the up CELL tips (0 = this volley does not tip it). */
    private final int tipShots;

    private Step(StepKind kind, Pose2 pose, IntakeSource source, int count, double seconds, boolean up, double maxPower,
                 String note) {
        this(kind, pose, source, count, seconds, up, maxPower, note, 0);
    }

    private Step(StepKind kind, Pose2 pose, IntakeSource source, int count, double seconds, boolean up, double maxPower,
                 String note, int tipShots) {
        this.kind = kind;
        this.pose = pose;
        this.source = source;
        this.count = count;
        this.seconds = seconds;
        this.up = up;
        this.maxPower = maxPower;
        this.note = note == null ? "" : note;
        this.tipShots = Math.max(0, tipShots);
    }

    public static Step start(Pose2 pose, String note) {
        return new Step(StepKind.START, pose, null, 0, 0, false, 0, note);
    }

    public static Step drive(Pose2 pose, double maxPower, String note) {
        return new Step(StepKind.DRIVE, pose, null, 0, 0, false, maxPower, note);
    }

    /** Intake until {@code count} more balls are counted, the cap of 4 is reached, or {@code seconds} pass. */
    public static Step intake(IntakeSource source, Pose2 pose, int count, double seconds, String note) {
        return new Step(StepKind.INTAKE, pose, source, count, seconds, false, 0.3, note);
    }

    /** Seat at the FLOWER (pose = seat pose) and pull up to {@code count} POLLEN, within {@code seconds}. */
    public static Step flower(Pose2 seat, int count, double seconds, String note) {
        return new Step(StepKind.FLOWER, seat, null, count, seconds, false, 0.3, note);
    }

    /** Fire until empty or {@code seconds} pass. */
    public static Step shoot(double seconds, String note) {
        return new Step(StepKind.SHOOT, null, null, 0, seconds, false, 0, note);
    }

    /**
     * Fire until empty or {@code seconds} pass; the AUTO shot-count model says the up CELL tips on shot {@code tipShots} of this
     * volley (the robot then swaps its HIVE state and waits {@code Vision.TIP_SETTLE_SEC} before the next shot). [VERIFY the
     * shot that tips on the real HIVE]
     */
    public static Step shootTip(double seconds, int tipShots, String note) {
        return new Step(StepKind.SHOOT, null, null, 0, seconds, false, 0, note, tipShots);
    }

    public static Step lift(boolean up, String note) {
        return new Step(StepKind.LIFT, null, null, 0, 1.0, up, 0, note);
    }

    public static Step waitFor(double seconds, String note) {
        return new Step(StepKind.WAIT, null, null, 0, seconds, false, 0, note);
    }

    public static Step waitForTip(double timeoutSec, String note) {
        return new Step(StepKind.WAIT_FOR_TIP, null, null, 0, timeoutSec, false, 0, note);
    }

    public static Step park(Pose2 pose, String note) {
        return new Step(StepKind.PARK, pose, null, 0, 0, false, 0.6, note);
    }

    public StepKind kind() {
        return kind;
    }

    /** Target or start pose (null for steps that do not move). */
    public Pose2 pose() {
        return pose;
    }

    public IntakeSource source() {
        return source;
    }

    public int count() {
        return count;
    }

    public double seconds() {
        return seconds;
    }

    public boolean up() {
        return up;
    }

    public double maxPower() {
        return maxPower;
    }

    public String note() {
        return note;
    }

    /** SHOOT: the shot of this volley that tips the up CELL (0 if it does not). */
    public int tipShots() {
        return tipShots;
    }

    /** The half-turn image of this step (red to blue). */
    Step forAlliance(Alliance a) {
        if (a == Alliance.RED || pose == null) {
            return this;
        }
        return new Step(kind, a.fromRed(pose, FieldPoints.SIZE_IN), source, count, seconds, up, maxPower, note, tipShots);
    }

    /** One-line description for the Driver Station and the README. */
    public String describe() {
        String p = pose == null ? "" : String.format(Locale.ROOT, " (%.1f, %.1f, %.0f deg)", pose.x, pose.y,
                pose.headingDegrees());
        String extra;
        switch (kind) {
            case INTAKE:
                extra = " " + source + " x" + count;
                break;
            case FLOWER:
                extra = " x" + count;
                break;
            case LIFT:
                extra = up ? " up" : " down";
                break;
            default:
                extra = "";
        }
        return kind + extra + p + (note.isEmpty() ? "" : ": " + note);
    }
}
