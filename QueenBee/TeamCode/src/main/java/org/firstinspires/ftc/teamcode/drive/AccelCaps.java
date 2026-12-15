package org.firstinspires.ftc.teamcode.drive;

import org.firstinspires.ftc.teamcode.config.QbTuning.DriveAccel;
import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.core.PortedFrom;

/**
 * The drive acceleration caps (PORT-MAP.md 8.1; decision 11, user decision U-6; championship D2): a robot-frame box of
 * four limits, front, rear, left, and right, per lift band, applied last to every drive command as a field-frame vector
 * slew that keeps the direction.
 * <ul>
 *   <li>Each side's tip limit is {@code g x (CG distance to the wheel contact line it would tip over) / (CG height)},
 *   from the CAD CG per lift band ({@code QbConfig.Mass}: stowed for the lift down, deployed for the lift up [VERIFY])
 *   and the wheel contacts ({@code QbConfig.Drive}); then the traction cap ({@link #TRACTION_MU} g, and the tunable
 *   {@code TeleOp.MU} from the push test); then the tunable box {@code TeleOp.BOX_*} per side and band; then the user's caps
 *   ({@code DriveAccel.CAP_LIFT_DOWN_G} 0.328 g, {@code CAP_LIFT_UP_G} 0.284 g, their brake twins when the command
 *   shrinks). Forward acceleration tips over the rear wheels, left over the right wheels.</li>
 *   <li>Lift key {@code s = clamp(h / lift travel, 0, 1)}, h the larger of the measured and target heights (the more
 *   careful); s = 1 until the lift is zeroed ({@link #liftKey}). Each side interpolates harmonically:
 *   {@code a(s) = 1 / ((1 - s) / a_down + s / a_up)}.</li>
 *   <li>The slew turns the field-frame change of the commanded velocity into the robot frame, scales it by the largest
 *   factor (at most 1) that keeps it inside the box over this loop, and turns it back; the user's cap also bounds the
 *   vector, so a diagonal is never harder than a straight move (PORT-MAP.md 8.1 vector slew). A spin at a constant field
 *   velocity is not limited. The turn has its own slew ({@code DriveAccel.TURN_SLEW_PER_SEC}).</li>
 * </ul>
 * Powers turn into speeds through {@code DriveAccel.FULL_POWER_SPEED_MPS} (never under the free speed, so a tune cannot
 * push the real acceleration over a cap; {@code TuningCeilingsTest}). Tunables are read through the step-3
 * {@link TuningView}. Pure Java, allocation-free after construction.
 */
@PortedFrom("skeleton:logic/drive/AccelLimiter.java")
public final class AccelCaps {
    /** Box sides (index order of {@link #box}). */
    public static final int FRONT = 0;
    public static final int REAR = 1;
    public static final int LEFT = 2;
    public static final int RIGHT = 3;

    /** Traction cap (fraction of g) built into {@link #tipLimit}; the live cap is {@code TeleOp.MU} [MEASURE by a push test]. */
    public static final double TRACTION_MU = 0.8; // TUNE

    // Tip limits per side and lift band (m/s^2), from the CAD CG and the wheel contacts: setup constants.
    private static final double[] TIP_DOWN = tipBox(QbConfig.Mass.CG_STOWED_X_M, QbConfig.Mass.CG_STOWED_Y_M,
            QbConfig.Mass.CG_STOWED_Z_M);
    private static final double[] TIP_UP = tipBox(QbConfig.Mass.CG_DEPLOYED_X_M, QbConfig.Mass.CG_DEPLOYED_Y_M,
            QbConfig.Mass.CG_DEPLOYED_Z_M);

    private final TuningView view;
    private final int slotDisable;
    private final int slotDown;
    private final int slotUp;
    private final int slotBrakeDown;
    private final int slotBrakeUp;
    private final int slotFullSpeed;
    private final int slotTurnSlew;
    private final int slotMaxDt;
    /** {@code TeleOp.BOX_*} per side (front, rear, left, right), lift down then lift up; -1 when the view lacks one. */
    private final int[] slotBoxDown = new int[4];
    private final int[] slotBoxUp = new int[4];
    private final int slotMu;

    /** The limited command in the field frame (power units) and the turn. */
    private double vx;
    private double vy;
    private double turn;
    private double heading;
    private boolean seeded;
    private double outFwd;
    private double outLeft;
    private boolean limited;
    private final double[] scratch = new double[4];

    /** Caps over the step-3 view (tests pass {@code new TuningShadow()}). */
    public AccelCaps(TuningView view) {
        this.view = view;
        slotDisable = need(view, "DriveAccel.DISABLE_ACCEL_CAP");
        slotDown = need(view, "DriveAccel.CAP_LIFT_DOWN_G");
        slotUp = need(view, "DriveAccel.CAP_LIFT_UP_G");
        slotBrakeDown = need(view, "DriveAccel.BRAKE_CAP_LIFT_DOWN_G");
        slotBrakeUp = need(view, "DriveAccel.BRAKE_CAP_LIFT_UP_G");
        slotFullSpeed = need(view, "DriveAccel.FULL_POWER_SPEED_MPS");
        slotTurnSlew = need(view, "DriveAccel.TURN_SLEW_PER_SEC");
        slotMaxDt = need(view, "DriveAccel.MAX_DT_SEC");
        String[] side = {"FRONT", "REAR", "LEFT", "RIGHT"};
        for (int i = 0; i < 4; i++) {
            slotBoxDown[i] = view.slotOf("TeleOp.BOX_" + side[i] + "_DOWN_G", 0);
            slotBoxUp[i] = view.slotOf("TeleOp.BOX_" + side[i] + "_UP_G", 0);
        }
        slotMu = view.slotOf("TeleOp.MU", 0);
    }

    private static int need(TuningView v, String name) {
        int s = v.slotOf(name, 0);
        if (s < 0) {
            throw new IllegalStateException("AccelCaps: tunable " + name + " is missing from the tuning view");
        }
        return s;
    }

    /** The tip limit box (m/s^2: front, rear, left, right) for a CG, capped by traction. */
    static double[] tipBox(double cgX, double cgY, double cgZ) {
        double rearX = Math.min(QbConfig.Drive.WHEEL_BL_X_M, QbConfig.Drive.WHEEL_BR_X_M);
        double frontX = Math.max(QbConfig.Drive.WHEEL_FL_X_M, QbConfig.Drive.WHEEL_FR_X_M);
        double leftY = Math.min(QbConfig.Drive.WHEEL_FL_Y_M, QbConfig.Drive.WHEEL_BL_Y_M);
        double rightY = Math.max(QbConfig.Drive.WHEEL_FR_Y_M, QbConfig.Drive.WHEEL_BR_Y_M);
        double g = DriveAccel.G_MPS2;
        double traction = TRACTION_MU * g;
        return new double[]{
                Math.min(traction, g * (cgX - rearX) / cgZ),   // front: tips over the rear contacts
                Math.min(traction, g * (frontX - cgX) / cgZ),  // rear: tips over the front contacts
                Math.min(traction, g * (cgY - rightY) / cgZ),  // left: tips over the right contacts
                Math.min(traction, g * (leftY - cgY) / cgZ),   // right: tips over the left contacts
        };
    }

    /** The tip-and-traction limit of one side and lift band (m/s^2), before the user's caps. */
    public static double tipLimit(int side, boolean liftUp) {
        return (liftUp ? TIP_UP : TIP_DOWN)[side];
    }

    /** {@code 1 / ((1 - s) / down + s / up)}, s clamped to 0..1 (NaN: 1, the careful side). */
    public static double harmonic(double down, double up, double s) {
        double k = Double.isNaN(s) ? 1.0 : Math.max(0.0, Math.min(1.0, s));
        return 1.0 / ((1.0 - k) / down + k / up);
    }

    /**
     * The lift key s: the larger of the measured and target heights over the lift travel, clamped; 1 until the lift is
     * zeroed or with an unreadable height.
     */
    public static double liftKey(boolean liftZeroed, double measuredM, double targetM) {
        if (!liftZeroed || Double.isNaN(measuredM)) {
            return 1.0;
        }
        double h = Double.isNaN(targetM) ? measuredM : Math.max(measuredM, targetM);
        return Math.max(0.0, Math.min(1.0, h / QbConfig.Lift.TRAVEL_M));
    }

    /** The box at lift key {@code s} (m/s^2, into {@code out[0..3]}: front, rear, left, right); brake caps if asked. */
    public void box(double s, boolean braking, double[] out) {
        double g = DriveAccel.G_MPS2;
        double userDown = g * view.getDouble(braking ? slotBrakeDown : slotDown);
        double userUp = g * view.getDouble(braking ? slotBrakeUp : slotUp);
        double traction = slotMu >= 0 ? g * view.getDouble(slotMu) : Double.POSITIVE_INFINITY;
        for (int i = 0; i < 4; i++) {
            double down = Math.min(Math.min(userDown, TIP_DOWN[i]), traction);
            double up = Math.min(Math.min(userUp, TIP_UP[i]), traction);
            if (slotBoxDown[i] >= 0) {
                down = Math.min(down, g * view.getDouble(slotBoxDown[i]));
            }
            if (slotBoxUp[i] >= 0) {
                up = Math.min(up, g * view.getDouble(slotBoxUp[i]));
            }
            out[i] = harmonic(down, up, s);
        }
    }

    /** The user's cap at {@code s} (m/s^2, harmonic between the lift-down and lift-up values). */
    public double userCap(double s, boolean braking) {
        double g = DriveAccel.G_MPS2;
        return harmonic(g * view.getDouble(braking ? slotBrakeDown : slotDown),
                g * view.getDouble(braking ? slotBrakeUp : slotUp), s);
    }

    /**
     * The largest acceleration (m/s^2) along a robot-frame direction {@code (ux, uy)} inside the box at {@code s}
     * (for {@code DriveToPose}'s distance profile). Allocation-free.
     */
    public double alongRobot(double s, double ux, double uy) {
        box(s, false, scratch);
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
        return Math.min(a, userCap(s, false));
    }

    /**
     * One loop: limits the wanted robot-frame power command ({@code wantFwd}, {@code wantLeft}, {@code wantTurn}) at
     * field heading {@code headingRad} and lift key {@code s} over {@code dtS} (capped at {@code MAX_DT_SEC}). Read the
     * result with {@link #forward()}, {@link #left()}, {@link #turn()}. The first call after {@link #reset} or
     * construction starts from rest.
     */
    public void limit(double wantFwd, double wantLeft, double wantTurn, double s, double headingRad, double dtS) {
        double dt = Double.isNaN(dtS) ? 0.0 : Math.max(0.0, Math.min(view.getDouble(slotMaxDt), dtS));
        heading = headingRad;
        seeded = true;
        double c = StrictMath.cos(headingRad);
        double sn = StrictMath.sin(headingRad);
        double wx = wantFwd * c - wantLeft * sn;
        double wy = wantFwd * sn + wantLeft * c;
        if (view.getBoolean(slotDisable)) {
            vx = wx;
            vy = wy;
            turn = wantTurn;
            limited = false;
            robotOut();
            return;
        }
        double dX = wx - vx;
        double dY = wy - vy;
        boolean braking = dX * vx + dY * vy < 0.0;
        // the change in the robot frame
        double rx = dX * c + dY * sn;
        double ry = -dX * sn + dY * c;
        box(s, braking, scratch);
        double perPower = dt / view.getDouble(slotFullSpeed);
        double capX = (rx >= 0 ? scratch[FRONT] : scratch[REAR]) * perPower;
        double capY = (ry >= 0 ? scratch[LEFT] : scratch[RIGHT]) * perPower;
        double k = 1.0;
        if (Math.abs(rx) > capX) {
            k = capX / Math.abs(rx);
        }
        if (Math.abs(ry) > capY) {
            k = Math.min(k, capY / Math.abs(ry));
        }
        // the user's cap is also a ceiling on the vector, so a diagonal is never harder than a straight move
        double capN = userCap(s, braking) * perPower;
        double n = StrictMath.hypot(rx, ry);
        if (n * k > capN) {
            k = capN / n;
        }
        limited = k < 1.0;
        vx += dX * k;
        vy += dY * k;
        double slew = view.getDouble(slotTurnSlew);
        if (slew > 0) {
            double t = slew * dt;
            turn += Math.max(-t, Math.min(t, wantTurn - turn));
        } else {
            turn = wantTurn;
        }
        robotOut();
    }

    private void robotOut() {
        double c = StrictMath.cos(heading);
        double sn = StrictMath.sin(heading);
        outFwd = vx * c + vy * sn;
        outLeft = -vx * sn + vy * c;
    }

    /** Starts the next loop from a robot-frame command applied some other way (a stop, a hold, the start of a mode). */
    public void reset(double appliedFwd, double appliedLeft, double appliedTurn, double headingRad) {
        double c = StrictMath.cos(headingRad);
        double sn = StrictMath.sin(headingRad);
        vx = appliedFwd * c - appliedLeft * sn;
        vy = appliedFwd * sn + appliedLeft * c;
        turn = appliedTurn;
        heading = headingRad;
        seeded = true;
        robotOut();
    }

    /** The largest power change in {@code dtS} for an acceleration {@code aMps2} (for tests and the park timer). */
    public double powerStep(double aMps2, double dtS) {
        return aMps2 * dtS / view.getDouble(slotFullSpeed);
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

    /** True when the last {@link #limit} cut the change. */
    public boolean limited() {
        return limited;
    }

    /** True once a command has been limited or reset. */
    public boolean seeded() {
        return seeded;
    }
}
