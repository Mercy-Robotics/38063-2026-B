package org.firstinspires.ftc.teamcode.sim;

import org.firstinspires.ftc.teamcode.config.generated.QbConfig;

/**
 * The goBILDA Pinpoint at tick level: pod counts from the true chassis motion, integrated in 2 ms sub-steps with
 * the device's settings and gyro. A reset or recalibrate takes 0.25 s, and the mean turn rate during it becomes the
 * gyro bias (the device assumes it is still) [MEASURE: whether recalibrate keeps the heading]. Faults are off
 * unless a scenario sets them.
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
    private double podScaleX;
    private double podScaleY;

    // Faults (off by default).
    /** A pod off the tiles: its count does not change (set by the world during a bump or a carry). */
    boolean podsLifted;
    /** A pod-heading fault: an extra device turn rate (rad/s) while READY. */
    double headingFaultRadPerS;
    /** The link is down (reads fail as NOT_READY with frozen values) for this long, s. */
    double linkDownLeftS;
    /** The device is off for this long, s; it restarts when power returns. */
    double powerOffLeftS;
    private boolean powerKeepsSettings;
    /** Restarts so far (power-up zeros after the first), truth for the tests. */
    int restarts;

    PinpointPlant(SimNoise noise, boolean spread, boolean preconfigured) {
        this.noise = noise;
        gyroScale = spread ? noise.gaussian(0.001) : 0.0;
        podScaleX = spread ? 1.0 + noise.uniform(-0.005, 0.005) : 1.0;
        podScaleY = spread ? 1.0 + noise.uniform(-0.005, 0.005) : 1.0;
        walkSigma = spread ? StrictMath.toRadians(0.3) / StrictMath.sqrt(60.0 * 60.0 * 60.0 / 3.0)
                : 0.0; // a walking turn rate that leaves 0.3 deg of heading drift (1 sigma) after a minute [est]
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

    /** Adds {@code e} (0.01 = 1%) to both pods' scale, on top of the per-seed spread. */
    void scaleError(double e) {
        podScaleX *= 1.0 + e;
        podScaleY *= 1.0 + e;
    }

    /** A slip: the device pose steps by (dx, dy) mm (device frame) and {@code dTheta} rad; the floor does not. */
    void injectSlip(double dxMm, double dyMm, double dThetaRad) {
        xMm += dxMm;
        yMm += dyMm;
        headingRad = wrap(headingRad + dThetaRad);
    }

    /** A pod-heading fault step: the device heading jumps by {@code dThetaRad}. */
    void injectHeadingStep(double dThetaRad) {
        headingRad = wrap(headingRad + dThetaRad);
    }

    /** A link loss of {@code seconds}: reads fail as NOT_READY with frozen values; the device keeps counting. */
    void injectLoss(double seconds) {
        linkDownLeftS = seconds;
    }

    /**
     * A loss of {@code seconds}. {@code restart}: the device loses power and restarts with pose 0, settings kept or
     * lost, zeroing however the robot is moving; otherwise only the link is lost.
     */
    void injectLoss(double seconds, boolean restart, boolean keepSettings) {
        if (!restart) {
            injectLoss(seconds);
            return;
        }
        powerOffLeftS = seconds;
        powerKeepsSettings = keepSettings;
        status = Status.NOT_READY;
    }

    /** The link is down or the device is off: a read fails. */
    boolean unreachable() {
        return linkDownLeftS > 0.0 || powerOffLeftS > 0.0;
    }

    /** A restart now (brownout, static, a loose cable): settings lost or kept, pose 0, power-up calibration. */
    void injectRestart(boolean keepSettings) {
        if (!keepSettings) {
            loseSettings();
        }
        xMm = 0.0;
        yMm = 0.0;
        headingRad = 0.0;
        restarts++;
        startCalibration(true);
    }

    /** CALIBRATING for 0.25 s, then position and heading 0 and a new bias. */
    void requestReset() {
        startCalibration(true);
    }

    /** {@code recalibrateIMU}: CALIBRATING for 0.25 s, then heading 0 and the new bias; the position stays [est]. */
    void requestRecalibrate() {
        startCalibration(false);
    }

    /** An injected restart (brownout, static): settings lost, pose zeroed, power-up calibration. */
    void injectRestart() {
        injectRestart(false);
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
     * radians).
     */
    void step(double dxR, double dyR, double dPsi, double h) {
        // True pod travel: a pod at (px, py) moves dx - dPsi * py forward and dy + dPsi * px sideways.
        if (!podsLifted) {
            podXMm += (dxR - dPsi * xPodY) * 1000.0 * podScaleX;
            podYMm += (dyR + dPsi * yPodX) * 1000.0 * podScaleY;
        }
        xTicks = (long) StrictMath.floor(podXMm * COUNTS_PER_MM);
        yTicks = (long) StrictMath.floor(podYMm * COUNTS_PER_MM);
        long dxTicks = xTicks - lastXTicks;
        long dyTicks = yTicks - lastYTicks;
        lastXTicks = xTicks;
        lastYTicks = yTicks;

        biasWalkRadPerS += noise.gaussian(walkSigma * StrictMath.sqrt(h));
        // a gyro senses every turn, also the ones a contact or a hand makes outside the drive's own rate
        double gyroRate = dPsi / h * (1.0 + gyroScale) - gyroBiasRadPerS + biasWalkRadPerS;

        if (linkDownLeftS > 0.0) {
            linkDownLeftS -= h;
        }
        if (powerOffLeftS > 0.0) {
            powerOffLeftS -= h;
            if (powerOffLeftS > 1e-12) {
                return;                                   // off: nothing counted, nothing integrated
            }
            powerOffLeftS = 0.0;
            injectRestart(powerKeepsSettings);
            return;
        }

        if (status == Status.CALIBRATING) {
            calibrateTurnSum += dPsi;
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
        if (headingFaultRadPerS != 0.0) {
            dTheta += headingFaultRadPerS * h;
        }
        double dxPod = dirX * dxTicks / countsPerMm;
        double dyPod = dirY * dyTicks / countsPerMm;
        // The X pod sits xOffset left and the Y pod yOffset forward of the tracking center.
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
