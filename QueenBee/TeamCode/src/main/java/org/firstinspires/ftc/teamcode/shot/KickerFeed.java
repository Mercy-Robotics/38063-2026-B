package org.firstinspires.ftc.teamcode.shot;

import org.firstinspires.ftc.teamcode.config.generated.QbConfig;

/**
 * The ball's speed into the pinch (SHOT-PHYSICS.md 5.1, 5.3): about 3.9 m/s with the lift down and 3.5 m/s raised
 * [MEASURE]. It is known before the solve (it depends only on the lift state), so the launch model's feed term is a
 * plain lookup. If the bench shows the kicker speed changes with the gate rate, this gets a measured table.
 */
public final class KickerFeed {
    /** Above this lift height the shot counts as "raised" (half the travel; trims and feed speed are keyed by it). */
    public static final double RAISED_ABOVE_M = 0.5 * QbConfig.Lift.TRAVEL_M;

    private final ShotParams params;

    public KickerFeed(ShotParams params) {
        this.params = params;
    }

    /** Feed speed (m/s) for a lift state. */
    public double speed(boolean raised) {
        return raised ? params.feedRaisedMps : params.feedDownMps;
    }

    /** Feed speed (m/s) for a lift height. */
    public double speedAtLift(double liftM) {
        return speed(raised(liftM));
    }

    /** The lift state of a height. */
    public static boolean raised(double liftM) {
        return liftM > RAISED_ABOVE_M;
    }
}
