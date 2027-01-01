package org.firstinspires.ftc.teamcode.sim;

import org.firstinspires.ftc.teamcode.config.generated.QbConfig;

import java.util.EnumSet;

/**
 * FULL: four 312 rpm motors, linear torque-speed, mecanum roller forces capped at mu N, rigid body with rolling
 * drag. SIMPLE: a first-order check plant; Pedro results must hold on both. Arena contact arrives as a pending
 * acceleration and displacement applied in the next step.
 */
public final class DrivePlant {
    /** Which drive model a run uses. */
    public enum Model { FULL, SIMPLE }

    // Motor values at 12 V, goBILDA 5203-2402-0019 (312 rpm) sheet [VERIFY with step tests].
    static final double V_NOMINAL = 12.0;
    static final double STALL_TORQUE_NM = 2.383;
    static final double STALL_CURRENT_A = 9.2;
    static final double FREE_CURRENT_A = 0.25;
    static final double DEAD_ZONE = 0.06;
    static final double MU = 0.9;                 // nominal tile traction [est until FL-06]
    // Per-seed ranges, all GUESS until the tile and motor tests.
    static final double MU_LOW = 0.55;
    static final double MU_HIGH = 1.10;
    /** Strafe speed over forward speed at the same power. */
    static final double STRAFE_LOW = 0.70;
    static final double STRAFE_HIGH = 0.95;
    /** Front-back, left-right, and diagonal load shift, each as a share of an even wheel load. */
    static final double LOAD_SHIFT = 0.10;
    /** Each motor's stall torque and free speed, as a share of the sheet's. */
    static final double TORQUE_LOW = 0.90;
    static final double TORQUE_HIGH = 1.05;
    static final double SPEED_LOW = 0.94;
    static final double SPEED_HIGH = 1.04;
    static final double ROLLING_DRAG_G = 0.03;    // [est]
    static final double G = 9.80665;

    // Simple check plant (StarterBot realistic drive).
    static final double SIMPLE_TAU_S = 0.15;
    static final double SIMPLE_TOP_FORWARD_MPS = 50.0 * 0.0254;
    static final double SIMPLE_TOP_STRAFE_MPS = 40.0 * 0.0254;
    static final double SIMPLE_TOP_TURN_RAD_PER_S = 5.0;

    // Ports order, the order of io/DriveOutputs.
    private static final int FL = 0;
    private static final int BL = 1;
    private static final int FR = 2;
    private static final int BR = 3;
    private static final double[] K = {-1.0, 1.0, 1.0, -1.0};

    final Model model;
    final double massKg;
    final double yawInertiaKgM2;
    final double wheelRadiusM;
    final double freeTreadMps;
    final double[] wheelX = new double[4];
    final double[] wheelY = new double[4];
    final double mu;
    final double strafeFactor;
    /** Each wheel's share of the weight (they sum to 1). */
    final double[] loadShare = {0.25, 0.25, 0.25, 0.25};
    final double[] torqueFactor = new double[4];
    final double[] speedFactor = new double[4];

    /** Four wheel powers in Ports order (FL, BL, FR, BR), landing at their write times. */
    final SimCommand[] power = {new SimCommand(0), new SimCommand(0), new SimCommand(0), new SimCommand(0)};
    /** 1 = BRAKE, 0 = FLOAT (zero-power behavior). */
    final SimCommand brake = new SimCommand(1);

    /** Battery current this step, A (the drive's share). */
    double currentA;
    /** Per-wheel force magnitude last step, N, and whether the traction cap clipped it. */
    final double[] wheelForceN = new double[4];
    final boolean[] wheelCapped = new boolean[4];

    DrivePlant(Model model, SimNoise noise, boolean spread, EnumSet<SimDraw> draws) {
        this.model = model;
        massKg = QbConfig.Mass.TOTAL_KG;
        yawInertiaKgM2 = QbConfig.Mass.YAW_INERTIA_KG_M2;
        wheelRadiusM = QbConfig.Drive.WHEEL_DIAMETER_M / 2.0;
        freeTreadMps = QbConfig.Drive.MOTOR_FREE_RAD_PER_S / QbConfig.Drive.MOTOR_TO_WHEEL_RATIO * wheelRadiusM;
        wheelX[FL] = QbConfig.Drive.WHEEL_FL_X_M;
        wheelY[FL] = QbConfig.Drive.WHEEL_FL_Y_M;
        wheelX[FR] = QbConfig.Drive.WHEEL_FR_X_M;
        wheelY[FR] = QbConfig.Drive.WHEEL_FR_Y_M;
        wheelX[BL] = QbConfig.Drive.WHEEL_BL_X_M;
        wheelY[BL] = QbConfig.Drive.WHEEL_BL_Y_M;
        wheelX[BR] = QbConfig.Drive.WHEEL_BR_X_M;
        wheelY[BR] = QbConfig.Drive.WHEEL_BR_Y_M;
        // The nominal spreads come first, then every range, so a value draws the same whichever others are on.
        double motor = spread ? 1.0 + noise.uniform(-0.05, 0.05) : 1.0;
        double traction = spread ? 1.0 + noise.uniform(-0.10, 0.10) : 1.0;
        double grip = noise.uniform(MU_LOW, MU_HIGH);
        double strafe = noise.uniform(STRAFE_LOW, STRAFE_HIGH);
        double front = noise.uniform(-LOAD_SHIFT, LOAD_SHIFT);
        double side = noise.uniform(-LOAD_SHIFT, LOAD_SHIFT);
        double diagonal = noise.uniform(-LOAD_SHIFT, LOAD_SHIFT);
        for (int i = 0; i < 4; i++) {
            double torque = noise.uniform(TORQUE_LOW, TORQUE_HIGH);
            double speed = noise.uniform(SPEED_LOW, SPEED_HIGH);
            torqueFactor[i] = draws.contains(SimDraw.MOTORS) ? torque : motor;
            speedFactor[i] = draws.contains(SimDraw.MOTORS) ? speed : 1.0;
        }
        mu = draws.contains(SimDraw.GRIP) ? grip : MU * traction;
        strafeFactor = draws.contains(SimDraw.STRAFE) ? strafe : 1.0;
        if (draws.contains(SimDraw.WHEEL_LOAD)) {
            for (int i = 0; i < 4; i++) {
                double x = i == FL || i == FR ? 1.0 : -1.0;
                double y = i == FL || i == BL ? 1.0 : -1.0;
                loadShare[i] = 0.25 * (1.0 + front * x + side * y + diagonal * x * y);
            }
        }
    }

    /** Applies the dead zone: no push under 0.06, then the rest of the range scaled to reach 1 at 1. */
    static double deadZone(double p) {
        double a = Math.abs(p);
        if (a <= DEAD_ZONE) {
            return 0.0;
        }
        return Math.signum(p) * (a - DEAD_ZONE) / (1.0 - DEAD_ZONE);
    }

    /** Advances the chassis by {@code h} seconds at battery voltage {@code batteryV}. */
    void step(SimChassis c, double batteryV, double h) {
        if (model == Model.SIMPLE) {
            stepSimple(c, h);
            return;
        }
        double cos = StrictMath.cos(c.headingRad);
        double sin = StrictMath.sin(c.headingRad);
        double vxr = cos * c.vxMps + sin * c.vyMps;
        double vyr = -sin * c.vxMps + cos * c.vyMps;
        double w = c.omegaRadPerS;
        double fx = 0.0;
        double fy = 0.0;
        double mz = 0.0;
        double current = 0.0;
        boolean brakeOn = brake.value != 0.0;
        for (int i = 0; i < 4; i++) {
            double p = power[i].value;
            double stallTorque = STALL_TORQUE_NM * torqueFactor[i];
            double capN = mu * massKg * G * loadShare[i];
            // The rollers slip sideways, so the wheel turns faster for the same strafe.
            double u = (vxr - w * wheelY[i]) + K[i] * (vyr / strafeFactor + w * wheelX[i]);
            double speedFrac = u / (freeTreadMps * speedFactor[i]);
            double torque;
            double motorCurrent;
            if (p == 0.0) {
                if (brakeOn) {
                    torque = -stallTorque * speedFrac;            // short: back-EMF only
                } else {
                    torque = 0.0;                                 // open circuit
                }
                motorCurrent = 0.0;
            } else {
                double pe = deadZone(p);
                double drive = pe * batteryV / V_NOMINAL;
                torque = stallTorque * (drive - speedFrac);
                motorCurrent = Math.abs(p) * Math.max(0.0, Math.signum(p) * STALL_CURRENT_A * (drive - speedFrac))
                        + FREE_CURRENT_A * Math.abs(p);
            }
            double push = torque / wheelRadiusM;                  // along x; the y part is k times it
            double mag = Math.abs(push) * StrictMath.sqrt(2.0);
            wheelCapped[i] = mag > capN;
            if (wheelCapped[i]) {
                push *= capN / mag;
                mag = capN;
            }
            wheelForceN[i] = mag;
            double fxi = push;
            double fyi = K[i] * push;
            fx += fxi;
            fy += fyi;
            mz += wheelX[i] * fyi - wheelY[i] * fxi;
            current += motorCurrent;
        }
        // Rolling drag, linear under 2 cm/s (and under 0.1 rad/s for yaw) so it never chatters at rest.
        double speed = StrictMath.sqrt(vxr * vxr + vyr * vyr);
        double drag = ROLLING_DRAG_G * massKg * G;
        double scale = drag / Math.max(speed, 0.02);
        fx -= scale * vxr;
        fy -= scale * vyr;
        double yawDrag = drag * 0.15;
        mz -= yawDrag * w / Math.max(Math.abs(w), 0.1);

        double axr = fx / massKg;
        double ayr = fy / massKg;
        double alpha = mz / yawInertiaKgM2;
        double ax = cos * axr - sin * ayr;
        double ay = sin * axr + cos * ayr;
        integrate(c, ax, ay, alpha, h);
        currentA = current;
    }

    private void stepSimple(SimChassis c, double h) {
        double fl = power[FL].value;
        double fr = power[FR].value;
        double rl = power[BL].value;
        double rr = power[BR].value;
        // Pedro's mix inverted: forward, strafe (left), turn (counterclockwise).
        double forward = deadZone((fl + fr + rl + rr) / 4.0);
        double strafe = deadZone((-fl + fr + rl - rr) / 4.0);
        double turn = deadZone((-fl + fr - rl + rr) / 4.0);
        double cos = StrictMath.cos(c.headingRad);
        double sin = StrictMath.sin(c.headingRad);
        double vxr = cos * c.vxMps + sin * c.vyMps;
        double vyr = -sin * c.vxMps + cos * c.vyMps;
        double a = h / SIMPLE_TAU_S;
        double axr = (forward * SIMPLE_TOP_FORWARD_MPS - vxr) * a / h;
        double ayr = (strafe * SIMPLE_TOP_STRAFE_MPS - vyr) * a / h;
        double alpha = (turn * SIMPLE_TOP_TURN_RAD_PER_S - c.omegaRadPerS) * a / h;
        integrate(c, cos * axr - sin * ayr, sin * axr + cos * ayr, alpha, h);
        currentA = 2.0 * (Math.abs(fl) + Math.abs(fr) + Math.abs(rl) + Math.abs(rr));   // [est] for the battery
    }

    /** Semi-implicit Euler (plants step semi-implicitly), plus a pending arena contact change. */
    private static void integrate(SimChassis c, double ax, double ay, double alpha, double h) {
        if (c.contactPending) {
            integrateWithContact(c, ax, ay, alpha, h);
            return;
        }
        c.axMps2 = ax;
        c.ayMps2 = ay;
        c.vxMps += ax * h;
        c.vyMps += ay * h;
        c.omegaRadPerS += alpha * h;
        c.xM += c.vxMps * h;
        c.yM += c.vyMps * h;
        c.headingRad += c.omegaRadPerS * h;
    }

    /** As {@link #integrate} with the arena's velocity change as acceleration and its correction as displacement. */
    private static void integrateWithContact(SimChassis c, double ax, double ay, double alpha, double h) {
        double inv = h > 0.0 ? 1.0 / h : 0.0;
        ax += c.contactDvx * inv;
        ay += c.contactDvy * inv;
        alpha += c.contactDomega * inv;
        c.axMps2 = ax;
        c.ayMps2 = ay;
        c.vxMps += ax * h;
        c.vyMps += ay * h;
        c.omegaRadPerS += alpha * h;
        c.xM += c.vxMps * h + c.contactDx;
        c.yM += c.vyMps * h + c.contactDy;
        c.headingRad += c.omegaRadPerS * h + c.contactDheading;
        c.contactApplied++;
        c.clearContact();
    }
}
