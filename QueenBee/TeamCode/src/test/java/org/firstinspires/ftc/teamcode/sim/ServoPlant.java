package org.firstinspires.ftc.teamcode.sim;

/**
 * A position servo with analog feedback: servo units [0, 1] map linearly to an angle, with a rate limit and
 * first-order lag [est]. Unpowered until the first write.
 */
final class ServoPlant {
    static final double FEEDBACK_FULL_V = 3.3;

    final SimCommand position;
    final double lowRad;
    final double highRad;
    final double rateRadPerS;
    final double lagS;
    final double feedbackNoiseV;
    private final SimNoise noise;

    boolean commanded;
    double angleRad;
    private double lagged;
    double feedbackV;

    ServoPlant(SimNoise noise, double lowRad, double highRad, double rateRadPerS, double lagS, double startPos,
               double feedbackNoiseV) {
        this.noise = noise;
        this.lowRad = lowRad;
        this.highRad = highRad;
        this.rateRadPerS = rateRadPerS;
        this.lagS = lagS;
        this.feedbackNoiseV = feedbackNoiseV;
        position = new SimCommand(startPos);
        angleRad = lowRad + startPos * (highRad - lowRad);
        lagged = angleRad;
        feedbackV = feedback();
    }

    void step(double h) {
        if (commanded) {
            double p = Math.max(0.0, Math.min(1.0, position.value));
            double target = lowRad + p * (highRad - lowRad);
            lagged += (target - lagged) * h / (lagS + h);
            double maxStep = rateRadPerS * h;
            angleRad += Math.max(-maxStep, Math.min(maxStep, lagged - angleRad));
        }
        feedbackV = feedback() + noise.gaussian(feedbackNoiseV);
    }

    /** More than 1 deg from its target. */
    boolean moving() {
        double p = Math.max(0.0, Math.min(1.0, position.value));
        return Math.abs(lowRad + p * (highRad - lowRad) - angleRad) > StrictMath.toRadians(1.0);
    }

    private double feedback() {
        return FEEDBACK_FULL_V * (angleRad - lowRad) / (highRad - lowRad);
    }
}
