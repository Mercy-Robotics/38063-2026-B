package org.firstinspires.ftc.teamcode.localization;

/**
 * A seed for the best pose (LOCALIZATION.md 6.1, 6.2, 7.6, 8.10, 11.7; {@code FieldPoseEstimator.seed}): where the robot
 * is, how sure that is, and why. Frame F (team field frame), meters and radians. Filled in place; {@link #seq} counts each
 * new seed so a reader sees a change without comparing doubles. {@code StartAssert} writes its start-pose request as one
 * of these (6.6.4) and re-sends it each loop until a READY reading matches.
 */
public final class PoseSeed {
    /** Why the pose is seeded. */
    public enum Kind {
        /** No seed yet. */
        NONE,
        /** The INIT confirm: the start spot from AutoSelector, robot touching the start wall (7.6). */
        INIT_CONFIRM,
        /** The START re-assert (6.6.4): the same start pose, re-taken from the first clean READY reading. */
        START,
        /** TeleOp INIT from a fresh AUTO hand-off (11.7, 6.1). */
        HANDOFF,
        /** The first tag lock with no seed (8.10). */
        FIRST_LOCK,
        /** A re-seed after a runtime Pinpoint loss and return ({@code PINPOINT_BACK}, 6.2). */
        RESEED
    }

    /** Why; {@link Kind#NONE} until the first {@link #set}. */
    public Kind kind = Kind.NONE;
    /** Pose in frame F. */
    public double xM;
    public double yM;
    public double headingRad;
    /** Sigma normal to the reference wall (m; 3 mm touching the rail at the start, 7.6). */
    public double sigmaNormalM;
    /** Sigma along the reference wall (m; 25 mm hand placement at the start, 7.6). */
    public double sigmaAlongM;
    /** Heading sigma (rad; 1.5 deg at the start, 7.6). */
    public double sigmaHeadingRad;
    /** The reference wall's normal direction in frame F (rad); the sigmas turn into field axes with it. */
    public double wallNormalRad;
    /** The loop time the seed was set (ns, the loop clock's base). */
    public long setNs;
    /** Incremented by each {@link #set} (0 = never seeded). */
    public int seq;

    /** Sets a new seed (and bumps {@link #seq}). */
    public void set(Kind kind, double xM, double yM, double headingRad, double sigmaNormalM, double sigmaAlongM,
                    double sigmaHeadingRad, double wallNormalRad, long setNs) {
        this.kind = kind;
        this.xM = xM;
        this.yM = yM;
        this.headingRad = headingRad;
        this.sigmaNormalM = sigmaNormalM;
        this.sigmaAlongM = sigmaAlongM;
        this.sigmaHeadingRad = sigmaHeadingRad;
        this.wallNormalRad = wallNormalRad;
        this.setNs = setNs;
        seq++;
    }

    /** True once a seed was set. */
    public boolean valid() {
        return kind != Kind.NONE;
    }

    /** Copies every field (the sequence number too). */
    public void copyFrom(PoseSeed o) {
        kind = o.kind;
        xM = o.xM;
        yM = o.yM;
        headingRad = o.headingRad;
        sigmaNormalM = o.sigmaNormalM;
        sigmaAlongM = o.sigmaAlongM;
        sigmaHeadingRad = o.sigmaHeadingRad;
        wallNormalRad = o.wallNormalRad;
        setNs = o.setNs;
        seq = o.seq;
    }

    /** Back to no seed (a new OpMode). */
    public void clear() {
        kind = Kind.NONE;
        xM = 0.0;
        yM = 0.0;
        headingRad = 0.0;
        sigmaNormalM = 0.0;
        sigmaAlongM = 0.0;
        sigmaHeadingRad = 0.0;
        wallNormalRad = 0.0;
        setNs = 0L;
        seq = 0;
    }
}
