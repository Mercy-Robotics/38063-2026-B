package org.firstinspires.ftc.teamcode.sim;

/**
 * A position servo with analog feedback (TEST-PLAN.md 6.3 hood row; also the escapement): the commanded position in servo
 * units [0, 1] maps linearly to an angle range, the output follows at a rate limit with a first-order lag, and the
 * feedback reads {@code 3.3 V} across the range [est until the bench calibration, M9]. Nothing is sent until the
 * first write ({@link #commanded} false): an unpowered servo stays where it is.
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

    private double feedback() {
        return FEEDBACK_FULL_V * (angleRad - lowRad) / (highRad - lowRad);
    }
}
