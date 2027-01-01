package org.firstinspires.ftc.teamcode.drive;

import org.firstinspires.ftc.teamcode.config.QbTuning.DriveAccel;
import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;

/**
 * The last step of every drive command: a field-frame slew that keeps the robot's acceleration inside a robot-frame box
 * (front, rear, left, right). Each side is the smallest of the CAD tip limit, the traction limit, and the live cap
 * {@code DriveAccel.CAP_LIFT_*_G}, interpolated harmonically between lift down (key 0) and lift up (key 1). Braking has
 * the same limits.
 */
public final class AccelCaps {
    static final double G_MPS2 = 9.80665;

    /** Chassis speed at full drive power. Never under the free speed, or a power step could pass a cap. */
    public static final double FULL_POWER_SPEED_MPS = 1.7; // VERIFY
    /** Turn power per second. */
    static final double TURN_SLEW_PER_SEC = 4.0;
    /** A longer loop is treated as this long (s). */
    static final double MAX_DT_SEC = 0.1;

    /** Indexes into {@link #box}. */
    public static final int FRONT = 0;
    public static final int REAR = 1;
    public static final int LEFT = 2;
    public static final int RIGHT = 3;

    /** Traction limit (fraction of g). */
    public static final double TRACTION_MU = 0.8; // MEASURE

    private static final double[] TIP_DOWN = tipBox(QbConfig.Mass.CG_STOWED_X_M, QbConfig.Mass.CG_STOWED_Y_M,
            QbConfig.Mass.CG_STOWED_Z_M);
    private static final double[] TIP_UP = tipBox(QbConfig.Mass.CG_DEPLOYED_X_M, QbConfig.Mass.CG_DEPLOYED_Y_M,
            QbConfig.Mass.CG_DEPLOYED_Z_M);

    /** The raised robot that stops dead against something at this speed rocks up to its balance point (m/s) [CAD mass]. */
    public static final double BUMP_LIFT_UP_MPS = bumpSpeed(QbConfig.Mass.CG_DEPLOYED_X_M, QbConfig.Mass.CG_DEPLOYED_Z_M);

    /**
     * All the speed at the center of mass turns into rocking over the nearer axle, and the rocking energy lifts the
     * center of mass over it. The mass counts as one point, which gives the lowest speed.
     */
    static double bumpSpeed(double cgX, double cgZ) {
        double rear = cgX - Math.min(QbConfig.Drive.WHEEL_BL_X_M, QbConfig.Drive.WHEEL_BR_X_M);
        double front = Math.max(QbConfig.Drive.WHEEL_FL_X_M, QbConfig.Drive.WHEEL_FR_X_M) - cgX;
        double r = StrictMath.hypot(Math.min(rear, front), cgZ);
        return StrictMath.sqrt(2.0 * G_MPS2 * (r - cgZ)) * r / cgZ;
    }

    private final TuningView view;
    private final int slotDown;
    private final int slotUp;

    /** The limited command: field-frame translation and turn, in power units. */
    private double vx;
    private double vy;
    private double turn;
    private double heading;
    private double outFwd;
    private double outLeft;
    private final double[] scratch = new double[4];

    public AccelCaps(TuningView view) {
        this.view = view;
        slotDown = need(view, "DriveAccel.CAP_LIFT_DOWN_G");
        slotUp = need(view, "DriveAccel.CAP_LIFT_UP_G");
    }

    private static int need(TuningView v, String name) {
        int s = v.slotOf(name, 0);
        if (s < 0) {
            throw new IllegalStateException("AccelCaps: tunable " + name + " is missing from the tuning view");
        }
        return s;
    }

    /** Front, rear, left, right (m/s^2). Each side tips over the opposite wheel contacts. */
    static double[] tipBox(double cgX, double cgY, double cgZ) {
        double rearX = Math.min(QbConfig.Drive.WHEEL_BL_X_M, QbConfig.Drive.WHEEL_BR_X_M);
        double frontX = Math.max(QbConfig.Drive.WHEEL_FL_X_M, QbConfig.Drive.WHEEL_FR_X_M);
        double leftY = Math.min(QbConfig.Drive.WHEEL_FL_Y_M, QbConfig.Drive.WHEEL_BL_Y_M);
        double rightY = Math.max(QbConfig.Drive.WHEEL_FR_Y_M, QbConfig.Drive.WHEEL_BR_Y_M);
        double g = G_MPS2;
        double traction = TRACTION_MU * g;
        return new double[]{
                Math.min(traction, g * (cgX - rearX) / cgZ),
                Math.min(traction, g * (frontX - cgX) / cgZ),
                Math.min(traction, g * (cgY - rightY) / cgZ),
                Math.min(traction, g * (leftY - cgY) / cgZ),
        };
    }

    /** The tip and traction limit of one side (m/s^2), before the user's caps. */
    public static double tipLimit(int side, boolean liftUp) {
        return (liftUp ? TIP_UP : TIP_DOWN)[side];
    }

    public static double harmonic(double down, double up, double s) {
        double k = Double.isNaN(s) ? 1.0 : Math.max(0.0, Math.min(1.0, s));
        return 1.0 / ((1.0 - k) / down + k / up);
    }

    /** 0 = lift down, 1 = lift up; 1 until the lift is zeroed or with an unreadable height. */
    public static double liftKey(boolean liftZeroed, double measuredM, double targetM) {
        if (!liftZeroed || Double.isNaN(measuredM)) {
            return 1.0;
        }
        double h = Double.isNaN(targetM) ? measuredM : Math.max(measuredM, targetM);
        return Math.max(0.0, Math.min(1.0, h / QbConfig.Lift.TRAVEL_M));
    }

    public void box(double s, double[] out) {
        double g = G_MPS2;
        double userDown = g * view.getDouble(slotDown);
        double userUp = g * view.getDouble(slotUp);
        for (int i = 0; i < 4; i++) {
            out[i] = harmonic(Math.min(userDown, TIP_DOWN[i]), Math.min(userUp, TIP_UP[i]), s);
        }
    }

    /** m/s^2 */
    public double userCap(double s) {
        return harmonic(G_MPS2 * view.getDouble(slotDown), G_MPS2 * view.getDouble(slotUp), s);
    }

    /** The largest acceleration (m/s^2) along a robot-frame direction at lift key {@code s}. */
    public double alongRobot(double s, double ux, double uy) {
        box(s, scratch);
        double n = StrictMath.hypot(ux, uy);
        if (!(n > 1e-12)) {
            return Math.min(Math.min(scratch[FRONT], scratch[REAR]), Math.min(scratch[LEFT], scratch[RIGHT]));
        }
        double ax = Math.abs(ux / n);
        double ay = Math.abs(uy / n);
        double capX = ux >= 0 ? scratch[FRONT] : scratch[REAR];
        double capY = uy >= 0 ? scratch[LEFT] : scratch[RIGHT];
        double a = Double.POSITIVE_INFINITY;
        if (ax > 1e-12) {
            a = capX / ax;
        }
        if (ay > 1e-12) {
            a = Math.min(a, capY / ay);
        }
        return Math.min(a, userCap(s));
    }

    /** One loop: limits a robot-frame power command at lift key {@code s}. */
    public void limit(double wantFwd, double wantLeft, double wantTurn, double s, double headingRad, double dtS) {
        double dt = Double.isNaN(dtS) ? 0.0 : Math.max(0.0, Math.min(MAX_DT_SEC, dtS));
        heading = headingRad;
        double c = StrictMath.cos(headingRad);
        double sn = StrictMath.sin(headingRad);
        double wx = wantFwd * c - wantLeft * sn;
        double wy = wantFwd * sn + wantLeft * c;
        double dX = wx - vx;
        double dY = wy - vy;
        // the change in the robot frame
        double rx = dX * c + dY * sn;
        double ry = -dX * sn + dY * c;
        box(s, scratch);
        double perPower = dt / FULL_POWER_SPEED_MPS;
        double capX = (rx >= 0 ? scratch[FRONT] : scratch[REAR]) * perPower;
        double capY = (ry >= 0 ? scratch[LEFT] : scratch[RIGHT]) * perPower;
        double k = 1.0;
        if (Math.abs(rx) > capX) {
            k = capX / Math.abs(rx);
        }
        if (Math.abs(ry) > capY) {
            k = Math.min(k, capY / Math.abs(ry));
        }
        // the user's cap also bounds the vector, so a diagonal is never harder than a straight move
        double capN = userCap(s) * perPower;
        double n = StrictMath.hypot(rx, ry);
        if (n * k > capN) {
            k = capN / n;
        }
        vx += dX * k;
        vy += dY * k;
        double t = TURN_SLEW_PER_SEC * dt;
        turn += Math.max(-t, Math.min(t, wantTurn - turn));
        robotOut();
    }

    private void robotOut() {
        double c = StrictMath.cos(heading);
        double sn = StrictMath.sin(heading);
        outFwd = vx * c + vy * sn;
        outLeft = -vx * sn + vy * c;
    }

    /** Starts the next loop from a robot-frame command applied some other way. */
    public void reset(double appliedFwd, double appliedLeft, double appliedTurn, double headingRad) {
        double c = StrictMath.cos(headingRad);
        double sn = StrictMath.sin(headingRad);
        vx = appliedFwd * c - appliedLeft * sn;
        vy = appliedFwd * sn + appliedLeft * c;
        turn = appliedTurn;
        heading = headingRad;
        robotOut();
    }

    public double forward() {
        return outFwd;
    }

    public double left() {
        return outLeft;
    }

    public double turn() {
        return turn;
    }
}
