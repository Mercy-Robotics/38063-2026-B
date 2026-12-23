package org.firstinspires.ftc.teamcode.localization;

import org.firstinspires.ftc.teamcode.io.OdometryInputs;
import org.firstinspires.ftc.teamcode.math.Angles;

/** The field pose from the Pinpoint and a seed offset alone: the reference {@link QbLocalizerTest} checks against. */
final class OdometryOnlyPose {
    private static final double M_PER_MM = 0.001;

    private boolean seedPending;
    private double seedXM;
    private double seedYM;
    private double seedHeadingRad;
    private double offXM;
    private double offYM;
    private double offHeadingRad;
    private double offCos = 1.0;
    private double offSin;
    private double xM;
    private double yM;
    private double headingRad;

    /** Seeds the field pose at the next reading (the offset absorbs it; the device is never written). */
    void requestSeed(double xMeters, double yMeters, double headingRadians) {
        seedPending = true;
        seedXM = xMeters;
        seedYM = yMeters;
        seedHeadingRad = headingRadians;
    }

    void update(OdometryInputs odo) {
        double ox = odo.xMm * M_PER_MM;
        double oy = odo.yMm * M_PER_MM;
        double oh = odo.headingRad;
        if (seedPending) {
            seedPending = false;
            offHeadingRad = Angles.normalize(seedHeadingRad - oh);
            offCos = StrictMath.cos(offHeadingRad);
            offSin = StrictMath.sin(offHeadingRad);
            offXM = seedXM - (offCos * ox - offSin * oy);
            offYM = seedYM - (offSin * ox + offCos * oy);
        }
        xM = offXM + offCos * ox - offSin * oy;
        yM = offYM + offSin * ox + offCos * oy;
        headingRad = Angles.normalize(oh + offHeadingRad);
    }

    double xM() {
        return xM;
    }

    double yM() {
        return yM;
    }

    double headingRad() {
        return headingRad;
    }
}
