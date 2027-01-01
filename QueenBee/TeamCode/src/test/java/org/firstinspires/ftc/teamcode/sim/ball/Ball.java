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
    /** How it is turned in the path ({@link BallHoles}). */
    double qx;
    double qy;
    double qz;
    double qw = 1.0;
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
    /** A {@link Where#FLOOR} ball near something it can hit: a live body until it rolls free or rests. */
    boolean lively;
    /** Where a plain floor ball ended the last step (m; NaN: it was not one). */
    public double wasX = Double.NaN;
    public double wasY;
    /** A robot pushed it in this step, or a ball that a robot pushed. */
    public boolean driven;
    /** Where a live ball began the step (m). */
    double fromX;
    double fromY;
    /** How far robots, and balls that a robot pushed, moved it out of themselves in this step (m). */
    double byX;
    double byY;
    /** The piece {@link #fly} was last made for (-1: none). */
    int bodyPiece = -1;
    /** When it first touched the ground outside the walls (ns). */
    long outNs = Long.MIN_VALUE;
    /** Times a person or the setup put this slot's ball somewhere: a view starts a new ball then. */
    public int placed;
    /** Where it entered the mouth, from the path's start (robot frame, m); it centers as it moves up the lane. */
    public double offX;
    public double offY;
    public double offZ;
    /** Vertical speed as this substep began (m/s): a ball already standing on the tiles is pressed, and does not bounce. */
    double inVz;
    /** Speed along the robot's ball path (m/s). */
    double pathMps;
    /** Speed in free flight from the kicker to the wheels (m/s; NaN: driven). */
    double riseMps = Double.NaN;
    /** The FLOWER that holds it (red wall, rear, blue wall, audience). */
    public int flower;
    /** Launched and not yet down. */
    public boolean shot;
    /** Fell out of a tipped HIVE and has touched nothing since (G409). */
    boolean spilling;
    /** Our robot touched it, and it has not been on a tile since (G405). */
    boolean swept;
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

    /** True while the 3D physics moves it. */
    public boolean live() {
        return where == Where.HIVE || where == Where.FLIGHT || where == Where.FLOWER || where == Where.BED
                || where == Where.FLOOR && lively;
    }

    /** Its speed (m/s); 0 asleep. */
    public double speedMps() {
        return live() ? asleep ? 0.0 : fly.speed() : Math.hypot(vx, vy);
    }

    /** True when a move of (vx, vy) in a step is more than its own speed: something pushed it, and it has that speed. */
    public static boolean pushed(double vx, double vy, double ownX, double ownY) {
        return Math.hypot(vx, vy) > Math.hypot(ownX, ownY) + 0.05;
    }

    /** The part of a push's speed {@code v} a ball keeps. */
    public static double keep(double v, double ownX, double ownY) {
        return Math.min(1.0, Math.max(SimTruth.SQUEEZE_MPS, Math.hypot(ownX, ownY)) / v);
    }

    /** Remembers where the robot took it. */
    void takenBy(RobotTruth t) {
        double c = StrictMath.cos(t.headingRad());
        double sn = StrictMath.sin(t.headingRad());
        offX = c * (x - t.xM()) + sn * (y - t.yM()) - IntakeCapture.HALF_LENGTH_M;
        offY = -sn * (x - t.xM()) + c * (y - t.yM());
        offZ = z - radius();
    }

    void set(int piece, Alliance color, Where where, double x, double y) {
        this.placed++;
        this.lively = false;
        this.wasX = Double.NaN;
        this.shot = false;
        this.spilling = false;
        this.outNs = Long.MIN_VALUE;
        this.offX = 0.0;
        this.offY = 0.0;
        this.offZ = 0.0;
        this.riseMps = Double.NaN;
        this.pathMps = 0.0;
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
