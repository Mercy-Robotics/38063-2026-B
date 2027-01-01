package org.firstinspires.ftc.teamcode.shot;

import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.math.Vec3;

/** The robot predicted at the ball's release, under constant acceleration; braking ends at rest. SI, frame F. */
final class ReleaseState {
    private static final double ALPHA_CLAMP_RAD_PER_S2 = 6.0;
    /** Times {@code sotmMaxAccelMps2}. */
    private static final double ACCEL_CLAMP_FACTOR = 1.25;
    private static final boolean BRAKE_TO_REST = !"false".equals(System.getProperty("brakeRest"));

    /** From the sensor read to the release. */
    double tauS;
    double x;
    double y;
    double theta;
    double vx;
    double vy;
    double omega;
    /** The robot is slow enough to be solved as still. */
    boolean still;
    private double turretX;
    private double turretY;

    private final ShotParams p;
    private final KickerFeed feed;

    ReleaseState(ShotParams p) {
        this.p = p;
        this.feed = new KickerFeed(p);
    }

    /** The loop's read-to-write time, the feed (later with the lift up or in a sag), and half a servo frame. */
    double tau(ShotInputs in, int piece) {
        double frame = in.pwmFrameS > 0.0 ? in.pwmFrameS : p.servoFrameS;
        double rtw = in.readToWriteS > 0.0 ? in.readToWriteS : 0.0;
        double late = feed.lateS(KickerFeed.raised(in.liftM), in.feedFrac);
        return rtw + p.cmdToReleaseS(piece) + late + 0.5 * frame;
    }

    void predict(ShotInputs in, double x0, double y0, double theta0, int piece) {
        double tau = tau(in, piece);
        double vx0 = in.velocityValid ? in.vxMps : 0.0;
        double vy0 = in.velocityValid ? in.vyMps : 0.0;
        double w0 = in.velocityValid ? in.omegaRadPerS : 0.0;
        double ax = in.axMps2;
        double ay = in.ayMps2;
        double al = ShotMath.limit(in.alphaRadPerS2, ALPHA_CLAMP_RAD_PER_S2);
        double aMax = ACCEL_CLAMP_FACTOR * p.sotmMaxAccelMps2;
        double a = Math.sqrt(ax * ax + ay * ay);
        if (a > aMax && a > 0.0) {
            ax *= aMax / a;
            ay *= aMax / a;
        }
        double v = Math.sqrt(vx0 * vx0 + vy0 * vy0);
        still = v < p.sotmLeadDeadbandMps && Math.abs(w0) < p.sotmLeadDeadbandRadPerS;
        if (still) {
            vx0 = 0.0;
            vy0 = 0.0;
            w0 = 0.0;
        }
        if (still || !Double.isFinite(ax) || !Double.isFinite(ay) || !Double.isFinite(al)) {
            ax = 0.0;
            ay = 0.0;
            al = 0.0;
        }
        tauS = tau;
        // braking takes the speed to 0 and not through it to the other side
        double along = vx0 * ax + vy0 * ay;
        double stopS = BRAKE_TO_REST && along < 0.0 ? (vx0 * vx0 + vy0 * vy0) / -along : Double.POSITIVE_INFINITY;
        double ta = Math.min(tau, stopS);
        x = x0 + vx0 * ta + 0.5 * ax * ta * ta;
        y = y0 + vy0 * ta + 0.5 * ay * ta * ta;
        theta = theta0 + w0 * tau + 0.5 * al * tau * tau;
        double tv = tau + p.velTauS;
        boolean atRest = tv >= stopS;
        vx = atRest ? 0.0 : vx0 + ax * tv;
        vy = atRest ? 0.0 : vy0 + ay * tv;
        omega = w0 + al * tv;
        double c = StrictMath.cos(theta);
        double s = StrictMath.sin(theta);
        turretX = x + c * QbConfig.Turret.AXIS_X_M - s * QbConfig.Turret.AXIS_Y_M;
        turretY = y + s * QbConfig.Turret.AXIS_X_M + c * QbConfig.Turret.AXIS_Y_M;
    }

    /** The release point for a turret and hood angle. */
    void point(double psi, double hood, double liftM, int piece, Vec3 out) {
        ReleaseGeometry.pointInField(x, y, theta, psi, hood, liftM, piece, out);
    }

    /** The launcher's velocity at a release point: the robot's, its turn, and the turret's turn. */
    double launcherVx(double py, double turretRate) {
        return vx - omega * (py - y) - turretRate * (py - turretY);
    }

    double launcherVy(double px, double turretRate) {
        return vy + omega * (px - x) + turretRate * (px - turretX);
    }

    /** The turret rate that keeps pointing at the aim point (rad/s, robot frame). */
    double turretFeedforward(double aimX, double aimY) {
        double dx = aimX - turretX;
        double dy = aimY - turretY;
        double r2 = dx * dx + dy * dy;
        if (!(r2 > 1e-9)) {
            return 0.0;
        }
        double tvx = vx - omega * (turretY - y);
        double tvy = vy + omega * (turretX - x);
        return (dy * tvx - dx * tvy) / r2 - omega;
    }
}
