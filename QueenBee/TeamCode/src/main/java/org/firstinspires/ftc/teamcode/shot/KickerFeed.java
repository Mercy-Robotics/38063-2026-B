package org.firstinspires.ftc.teamcode.shot;

import org.firstinspires.ftc.teamcode.config.generated.QbConfig;

/** The ball's speed into the pinch, by lift state. */
public final class KickerFeed {
    /** Above this lift height the shot counts as raised (feed speed and trims). */
    public static final double RAISED_ABOVE_M = 0.5 * QbConfig.Lift.TRAVEL_M;

    private final ShotParams params;

    public KickerFeed(ShotParams params) {
        this.params = params;
    }

    public double speed(boolean raised) {
        return raised ? params.feedRaisedMps : params.feedDownMps;
    }

    public static boolean raised(double liftM) {
        return liftM > RAISED_ABOVE_M;
    }
}
