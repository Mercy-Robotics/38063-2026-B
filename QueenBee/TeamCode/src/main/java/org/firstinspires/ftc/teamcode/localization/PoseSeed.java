package org.firstinspires.ftc.teamcode.localization;

/** A seed for the best pose: where the robot is, how sure that is, and why. Field frame F, meters and radians. */
public final class PoseSeed {
    /** Why the pose is seeded. */
    public enum Kind {
        /** No seed yet. */
        NONE,
        /** The INIT confirm: the start spot, robot touching the start wall. */
        INIT_CONFIRM,
        /** The START re-assert of the same pose. */
        START
    }

    public Kind kind = Kind.NONE;
    public double xM;
    public double yM;
    public double headingRad;
    /** Sigmas normal to and along the reference wall (m), and of the heading (rad). */
    public double sigmaNormalM;
    public double sigmaAlongM;
    public double sigmaHeadingRad;
    /** The reference wall's normal direction (rad). */
    public double wallNormalRad;
    /** The loop time the seed was set. */
    public long setNs;
    /** Counts each {@link #set}, so a reader sees a new seed. */
    public int seq;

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

    public boolean valid() {
        return kind != Kind.NONE;
    }

    public void copyFrom(PoseSeed o) {
        set(o.kind, o.xM, o.yM, o.headingRad, o.sigmaNormalM, o.sigmaAlongM, o.sigmaHeadingRad, o.wallNormalRad, o.setNs);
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
