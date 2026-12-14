package org.firstinspires.ftc.teamcode.sim;

import org.firstinspires.ftc.teamcode.config.generated.QbConfig;

/**
 * The goBILDA Pinpoint at tick level (TEST-PLAN.md 6.3, {@code SIMULATORS.md} 11.5 item 1; M1-PLAN.md 5.3).
 *
 * <p>Pod counts are rebuilt from the true chassis motion at the pod positions ({@code QbConfig.Odometry}) and quantized
 * to the pod's counts (goBILDA 4-bar pod, 19.894 counts per mm). A Pinpoint-like integrator runs in the world's 2 ms
 * sub-steps with the device's own settings (offsets, resolution, directions, yaw scalar) and its own gyro (scale
 * error, random-walk bias, white noise scaled by sqrt(dt)), and reports READY or not.
 *
 * <p>The gyro zero (TEST-PLAN.md 13 item 14 [est until FL-16]): a reset or a recalibrate takes 0.25 s
 * (CALIBRATING), and the mean true turn rate during it becomes the gyro bias, because the device assumes it is still.
 * Power-up does the same at time 0. While CALIBRATING the outputs hold. A reset zeroes the position and the heading;
 * a recalibrate keeps the position and zeroes the heading [MEASURE: FL-16, whether it keeps the heading]. An injected
 * restart loses the settings (offsets 0, directions forward, yaw scalar 1 [est]) and zeroes the pose, then calibrates.
 *
 * <p>M1 code writes no settings (PinpointSetup is M3), so the M1 scenarios start the device {@link #preconfigured}:
 * the settings already match {@code QbConfig}. A position write does not exist (LOCALIZATION.md 6.1).
 */
final class PinpointPlant {
    /** Device status (the SDK's {@code DeviceStatus}, reduced). */
    enum Status { READY, CALIBRATING, NOT_READY, FAULT_BAD_READ }

    static final double COUNTS_PER_MM = 19.89436789;    // goBILDA 4-bar pod
    static final double CALIBRATE_S = 0.25;
    static final double DEVICE_HZ = 1500.0;             // [est]
    static final double VELOCITY_TAU_S = 0.01;          // [est] the device's velocity smoothing

    // Pod positions on the robot (meters, robot frame).
    final double xPodY = QbConfig.Odometry.POD_FORWARD_CENTER_Y_M;   // the forward (X) pod's sideways position
    final double yPodX = QbConfig.Odometry.POD_STRAFE_CENTER_X_M;    // the strafe (Y) pod's forward position

    // True pod motion (mm, unquantized) and the counts it gives.
    private double podXMm;
    private double podYMm;
    long xTicks;
    long yTicks;
    private long lastXTicks;
    private long lastYTicks;

    // Device settings.
    double xOffsetMm;
    double yOffsetMm;
    double countsPerMm;
    double dirX = 1.0;
    double dirY = 1.0;
    double yawScalar = 1.0;
    boolean settingsLost;

    // Device gyro and state.
    final double gyroScale;
    double gyroBiasRadPerS;
    private double biasWalkRadPerS;
    private final double walkSigma;
    private final double whiteSigma;
    Status status = Status.CALIBRATING;
    private double calibrateLeftS = CALIBRATE_S;
    private double calibrateTurnSum;
    private double calibrateTime;
    private boolean calibrateZeroesPosition = true;

    // Device outputs (device frame: x forward and y left at the zero, mm and rad).
    double xMm;
    double yMm;
    double headingRad;
    double vxMmPerS;
    double vyMmPerS;
    double omegaRadPerS;

    private final SimNoise noise;
    private final double podScaleX;
    private final double podScaleY;

    PinpointPlant(SimNoise noise, boolean spread, boolean preconfigured) {
        this.noise = noise;
        gyroScale = spread ? noise.gaussian(0.001) : 0.0;
        podScaleX = spread ? 1.0 + noise.uniform(-0.005, 0.005) : 1.0;
        podScaleY = spread ? 1.0 + noise.uniform(-0.005, 0.005) : 1.0;
        walkSigma = spread ? StrictMath.toRadians(0.3) / 60.0 : 0.0;      // heading drift 0.3 deg/min [est]
        whiteSigma = spread ? StrictMath.toRadians(0.02) : 0.0;           // [est]
        countsPerMm = COUNTS_PER_MM;
        if (preconfigured) {
            applySettings(QbConfig.Odometry.X_POD_OFFSET_M * 1000.0, QbConfig.Odometry.Y_POD_OFFSET_M * 1000.0,
                    COUNTS_PER_MM, 1.0, 1.0, 1.0);
        } else {
            loseSettings();
        }
    }

    /** A settings write (offsets, resolution, directions, yaw scalar), as {@code requestWriteSettings} sends. */
    void applySettings(double xOffsetMm, double yOffsetMm, double countsPerMm, double dirX, double dirY,
                       double yawScalar) {
        this.xOffsetMm = xOffsetMm;
        this.yOffsetMm = yOffsetMm;
        this.countsPerMm = countsPerMm;
        this.dirX = dirX;
        this.dirY = dirY;
        this.yawScalar = yawScalar;
        settingsLost = false;
    }

    private void loseSettings() {
        xOffsetMm = 0.0;
        yOffsetMm = 0.0;
        countsPerMm = COUNTS_PER_MM;
        dirX = 1.0;
        dirY = 1.0;
        yawScalar = 1.0;
        settingsLost = true;
    }

    /** {@code resetPosAndIMU}: CALIBRATING for 0.25 s, then position and heading 0, bias from the mean turn rate. */
    void requestReset() {
        startCalibration(true);
    }

    /** {@code recalibrateIMU}: CALIBRATING for 0.25 s, then heading 0 and the new bias; the position stays [est]. */
    void requestRecalibrate() {
        startCalibration(false);
    }

    /** An injected restart (brownout, static): settings lost, pose zeroed, power-up calibration. */
    void injectRestart() {
        loseSettings();
        xMm = 0.0;
        yMm = 0.0;
        headingRad = 0.0;
        startCalibration(true);
    }

    private void startCalibration(boolean zeroPosition) {
        status = Status.CALIBRATING;
        calibrateLeftS = CALIBRATE_S;
        calibrateTurnSum = 0.0;
        calibrateTime = 0.0;
        calibrateZeroesPosition = zeroPosition;
    }

    /**
     * One sub-step: the true robot-frame motion over {@code h} seconds ({@code dxR}, {@code dyR} meters, {@code dPsi}
     * radians) and the true turn rate.
     */
    void step(double dxR, double dyR, double dPsi, double trueOmega, double h) {
        // True pod travel: a pod at (px, py) moves dx - dPsi * py forward and dy + dPsi * px sideways.
        podXMm += (dxR - dPsi * xPodY) * 1000.0 * podScaleX;
        podYMm += (dyR + dPsi * yPodX) * 1000.0 * podScaleY;
        xTicks = (long) StrictMath.floor(podXMm * COUNTS_PER_MM);
        yTicks = (long) StrictMath.floor(podYMm * COUNTS_PER_MM);
        long dxTicks = xTicks - lastXTicks;
        long dyTicks = yTicks - lastYTicks;
        lastXTicks = xTicks;
        lastYTicks = yTicks;

        biasWalkRadPerS += noise.gaussian(walkSigma * StrictMath.sqrt(h));
        double gyroRate = trueOmega * (1.0 + gyroScale) - gyroBiasRadPerS + biasWalkRadPerS;

        if (status == Status.CALIBRATING) {
            calibrateTurnSum += trueOmega * h;
            calibrateTime += h;
            calibrateLeftS -= h;
            if (calibrateLeftS <= 1e-12) {
                gyroBiasRadPerS = calibrateTime > 0.0 ? calibrateTurnSum / calibrateTime : 0.0;
                headingRad = 0.0;
                if (calibrateZeroesPosition) {
                    xMm = 0.0;
                    yMm = 0.0;
                }
                vxMmPerS = 0.0;
                vyMmPerS = 0.0;
                omegaRadPerS = 0.0;
                status = Status.READY;
            }
            return;
        }

        double dTheta = (gyroRate * h + noise.gaussian(whiteSigma * StrictMath.sqrt(h))) * yawScalar;
        double dxPod = dirX * dxTicks / countsPerMm;
        double dyPod = dirY * dyTicks / countsPerMm;
        // Offset correction: the X pod sits xOffset to the left, the Y pod yOffset forward of the tracking center.
        double dxC = dxPod + dTheta * xOffsetMm;
        double dyC = dyPod - dTheta * yOffsetMm;
        double mid = headingRad + dTheta / 2.0;
        double c = StrictMath.cos(mid);
        double s = StrictMath.sin(mid);
        double dX = c * dxC - s * dyC;
        double dY = s * dxC + c * dyC;
        xMm += dX;
        yMm += dY;
        headingRad = wrap(headingRad + dTheta);
        double a = h / (VELOCITY_TAU_S + h);
        vxMmPerS += a * (dX / h - vxMmPerS);
        vyMmPerS += a * (dY / h - vyMmPerS);
        omegaRadPerS += a * (dTheta / h - omegaRadPerS);
    }

    static double wrap(double a) {
        double w = a % (2.0 * StrictMath.PI);
        if (w <= -StrictMath.PI) {
            w += 2.0 * StrictMath.PI;
        } else if (w > StrictMath.PI) {
            w -= 2.0 * StrictMath.PI;
        }
        return w;
    }
}
