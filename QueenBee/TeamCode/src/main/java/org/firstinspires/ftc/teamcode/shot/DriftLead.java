package org.firstinspires.ftc.teamcode.shot;

/** The still-robot limits of a preset or hand shot, which has no lead for robot motion. */
public final class DriftLead {
    /** 3 in/s. */
    public static final double STILL_MAX_SPEED_MPS = 3.0 * 0.0254;
    public static final double STILL_MAX_YAW_RAD_PER_S = Math.toRadians(15.0);

    private DriftLead() {
    }
}
