package org.firstinspires.ftc.teamcode.localization;

/** The filtered field velocity and acceleration, from the odometry's own velocity: a correction is never velocity. */
final class FieldVelocity {
    private static final double VEL_TAU_S = 0.03;
    private static final double ACC_TAU_S = 0.1;
    private static final double ACC_CLIP_MPS2 = 4.0;

    double vx;
    double vy;
    double ax;
    double ay;
    private double lastVx;
    private double lastVy;
    private boolean init;

    /** The next update starts the filter at its reading. */
    void reset() {
        init = false;
    }

    void update(double rawVx, double rawVy, double dtS) {
        if (!init) {
            vx = rawVx;
            vy = rawVy;
            ax = 0;
            ay = 0;
            init = true;
        } else if (dtS > 0) {
            double a = dtS / (VEL_TAU_S + dtS);
            vx += (rawVx - vx) * a;
            vy += (rawVy - vy) * a;
            double aa = dtS / (ACC_TAU_S + dtS);
            ax += ((vx - lastVx) / dtS - ax) * aa;
            ay += ((vy - lastVy) / dtS - ay) * aa;
            double mag = accel();
            if (mag > ACC_CLIP_MPS2) {
                ax *= ACC_CLIP_MPS2 / mag;
                ay *= ACC_CLIP_MPS2 / mag;
            }
        } else {
            return;
        }
        lastVx = vx;
        lastVy = vy;
    }

    double speed() {
        return Math.sqrt(vx * vx + vy * vy);
    }

    double accel() {
        return Math.sqrt(ax * ax + ay * ay);
    }
}
