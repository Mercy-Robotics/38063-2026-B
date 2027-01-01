package org.firstinspires.ftc.teamcode.sim.ball;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.sim.SimTruth;

/** A POLLEN or NECTAR in the sim's true world; robot code never sees one. */
public final class Ball {
    /** Piece codes (the same numbers as {@code sim/shot/ShotTruthWorld}). */
    public static final int POLLEN = 0;
    public static final int NECTAR = 1;
    /** Ball masses (kg) [est, MEASURE]; only their ratio matters. */
    public static final double POLLEN_MASS_KG = SimTruth.POLLEN_KG;
    public static final double NECTAR_MASS_KG = SimTruth.NECTAR_KG;

    /** Where a ball is. */
    public enum Where {
        /** Not in play (a spare slot, or a NECTAR still in the alliance area). */
        NONE,
        /** On the tiles. */
        FLOOR,
        /** In the robot's indexer path ({@link #s}). */
        PATH,
        /** On the shovel bed, lifted from a FLOWER (transitive CONTROL). */
        BED,
        /** Launched, flying until {@link #landNs}. */
        FLIGHT,
        /** At rest or settling in a HIVE CELL as a live body ({@link AirPhysics}). */
        HIVE,
        /** Inside a FLOWER's tube, a live body ({@link #flower}). */
        FLOWER,
        /** In a HIVE CELL (counted by the HIVE, the slot is free). */
        CELL,
        /** Left the field. */
        OUT
    }

    public final int id;
    public int piece = POLLEN;
    /** NECTAR color; POLLEN has none (RED by convention, never read). */
    public Alliance color = Alliance.RED;
    public Where where = Where.NONE;
    /** Field position (frame F, m) and floor velocity (m/s). */
    public double x;
    public double y;
    public double z;
    public double vx;
    public double vy;
    /** Spin, as the floor speed it would roll at (m/s): equal to the velocity when the ball rolls without sliding. */
    public double ux;
    public double uy;
    /** Path position (m from the mouth) while {@link Where#PATH}. */
    public double s;
    /** The S1 window: the last entry and exit times (ns; exit {@code Long.MAX_VALUE} while inside). */
    public long s1EnterNs = Long.MIN_VALUE;
    public long s1ExitNs = Long.MIN_VALUE;
    /** Landing time of a flight (ns) and what it lands as. */
    public long landNs;
    public boolean landsInCell;
    /** Floor velocity where a missed shot lands (m/s). */
    public double landVx;
    public double landVy;
    public int landHive;
    /** The live body while {@link Where#FLIGHT} or {@link Where#HIVE} in the physical mode. */
    public final org.firstinspires.ftc.teamcode.sim.shot.TruthFlight fly = new org.firstinspires.ftc.teamcode.sim.shot.TruthFlight();
    boolean asleep;
    /** The FLOWER that holds it (red wall, rear, blue wall, audience). */
    public int flower;
    /** Launched and not yet down. */
    boolean shot;
    /** This ball already had its capture draw in the current contact with the mouth (and it failed). */
    public boolean missedCapture;
    /** Captures so far (a ball can be shot, land, and be picked up again). */
    public int captures;

    Ball(int id) {
        this.id = id;
    }

    /** Ball radius (m), from the manual sizes in {@code FieldConfig} (manual 9.8). */
    public double radius() {
        return 0.5 * (piece == POLLEN ? FieldConfig.PIECE_POLLEN_DIAMETER_M : FieldConfig.PIECE_NECTAR_DIAMETER_M);
    }

    /** Ball mass (kg) [est], {@link #POLLEN_MASS_KG} or {@link #NECTAR_MASS_KG}. */
    public double massKg() {
        return piece == POLLEN ? POLLEN_MASS_KG : NECTAR_MASS_KG;
    }

    /** True for a NECTAR of the given alliance's color. */
    public boolean nectarOf(Alliance a) {
        return piece == NECTAR && color == a;
    }

    void set(int piece, Alliance color, Where where, double x, double y) {
        this.piece = piece;
        this.color = color;
        this.where = where;
        this.x = x;
        this.y = y;
        this.z = radius();
        this.vx = 0.0;
        this.vy = 0.0;
        this.ux = 0.0;
        this.uy = 0.0;
        this.s = 0.0;
        this.s1EnterNs = Long.MIN_VALUE;
        this.s1ExitNs = Long.MIN_VALUE;
        this.missedCapture = false;
    }
}
