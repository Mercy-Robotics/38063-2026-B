package org.firstinspires.ftc.teamcode.io;

import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.logging.LogFields;
import org.firstinspires.ftc.teamcode.logging.LogRecord;

/**
 * OpMode phase, kind, and alliance, plus the start-pose seed request and AUTO's turret zero and FLOWER pulls. Nothing
 * moves in INIT.
 * {@code Robot} copies the last {@code seedPose} request in before logging and applies it once when {@code seedSeq}
 * changes, so a robot log replays with no setup.
 */
public final class MatchInputs implements LogFields {
    public enum Phase { INIT, RUNNING, STOPPED }

    public enum Kind { AUTO, TELEOP, PIT, TUNING }

    private static final Phase[] PHASE_VALUES = Phase.values();
    private static final Kind[] KIND_VALUES = Kind.values();
    private static final Alliance[] ALLIANCE_VALUES = Alliance.values();

    public Phase phase = Phase.INIT;
    public boolean started;
    public boolean stopRequested;
    public Kind opModeKind = Kind.TELEOP;
    public Alliance alliance = Alliance.RED;
    public int seedSeq; // 0 = no request; each request adds one
    /** The requested field pose (Pedro frame). */
    public double seedXM;
    public double seedYM;
    public double seedHeadingRad;
    /** AUTO's turret zero, handed to TeleOp in INIT ({@code TurretZero.Carry}). */
    public boolean turretCarryValid;
    public double turretCarryOffsetCounts;
    public long turretCarryRaw;
    public long turretCarryNs;
    /** TeleOp: AUTO's {@code FlowerBelief.Carry} masks; both 0 = none, or too old. */
    public int flowersPulled;
    public int flowersLeft;
    /** TeleOp: the thirds of a POLLEN AUTO left in our up CELL; below 0 = unknown. */
    public int cellThirds = -1;
    /** TeleOp: the side of our HIVE that was up after AUTO, 1 = audience, 0 = rear; below 0 = unknown. Used without a Limelight. */
    public int hiveSide = -1;
    /** TeleOp: the balls AUTO left aboard; below 0 = unknown, or too old. */
    public int heldCount = -1;
    /** TeleOp: how many loose balls AUTO hands over in {@link #looseBalls}; below 0 = no hand-over. */
    public int looseCount = -1;
    /** Each ball as {@code BallTracker.pack} makes it. */
    public final int[] looseBalls = new int[MAX_LOOSE];
    public static final int MAX_LOOSE = 24;

    @Override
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
        r.putBool(turretCarryValid);
        r.putDouble(turretCarryOffsetCounts);
        r.putLong(turretCarryRaw);
        r.putLong(turretCarryNs);
        r.putInt(flowersPulled);
        r.putInt(flowersLeft);
        r.putInt(cellThirds);
        r.putInt(hiveSide);
        r.putInt(heldCount);
        r.putInt(looseCount);
        r.putInts(looseBalls, MAX_LOOSE);
    }

    @Override
    public void read(LogRecord r) {
        phase = r.getEnum(PHASE_VALUES, Phase.INIT);
        started = r.getBool();
        stopRequested = r.getBool();
        opModeKind = r.getEnum(KIND_VALUES, Kind.TELEOP);
        alliance = r.getEnum(ALLIANCE_VALUES, Alliance.RED);
        seedSeq = r.getInt();
        seedXM = r.getDouble();
        seedYM = r.getDouble();
        seedHeadingRad = r.getDouble();
        turretCarryValid = r.getBool();
        turretCarryOffsetCounts = r.getDouble();
        turretCarryRaw = r.getLong();
        turretCarryNs = r.getLong();
        flowersPulled = r.getInt();
        flowersLeft = r.getInt();
        cellThirds = r.getInt();
        hiveSide = r.getInt();
        heldCount = r.getInt();
        looseCount = r.getInt();
        r.getInts(looseBalls, MAX_LOOSE);
    }
}
