package org.firstinspires.ftc.teamcode.shot;

import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.io.IndexerOutputs;

/**
 * The ball's climb from the column to the wheels, by lift state: its speed into the pinch and its time. {@code frac} is
 * {@link ShotInputs#feedFrac}: in a battery sag the column throws slower.
 */
public final class KickerFeed {
    /** Above this lift height the shot counts as raised (feed speed, climb, and trims). */
    public static final double RAISED_ABOVE_M = 0.5 * QbConfig.Lift.TRAVEL_M;
    /** The column's throw at the indexer's full forward volts, with no drag (m/s). */
    static final double THROW_MPS = QbConfig.Indexer.BALL_SPEED_MPS * IndexerOutputs.MAX_FORWARD_V / 12.0;
    /** Column top to the wheels with the lift down (m) [CAD layout]. */
    static final double CLIMB_M = 0.113;

    /** The kicker's surface speed at the kick with one ball aboard, at the full forward volts (m/s) [simulated match]. MEASURE */
    static final double ONE_BALL_MPS = 3.1;
    /** Each ball that waits behind slows it by this share [est, 0.05 to 0.20]. MEASURE */
    static final double DRAG_PER_WAITING_BALL = 0.12;
    /** With more aboard the ball falls back onto the kicker and jams the gate, so the lift stays down. */
    static final int RAISED_MAX_BALLS = 2;
    /**
     * The lift goes up for a throw of at least this (m/s); a NECTAR needs less. 2.39 with no loss, 2.64 at the middle
     * guess, 3.21 at the worst. MEASURE
     */
    static final double RAISE_POLLEN_MPS = 2.64;
    static final double RAISE_NECTAR_MPS = 2.44;
    /** A volley with the lift up goes on down to this much less, so a small sag does not stop it. */
    static final double RAISED_SLACK_MPS = 0.1;

    private final ShotParams params;

    public KickerFeed(ShotParams params) {
        this.params = params;
    }

    /** The throw of the first of {@code balls} aboard, with the others dragging on the rollers, under the forward volt limit (m/s). */
    public static double throwMps(int balls, double batteryV) {
        return ONE_BALL_MPS * Math.min(1.0, batteryV / 12.0) * (1.0 - DRAG_PER_WAITING_BALL * Math.max(0, balls - 1));
    }

    /** m/s; 0 = the ball falls short of the wheels. */
    public double speed(boolean raised, double frac) {
        double full = raised ? params.feedRaisedMps : params.feedDownMps;
        return Math.sqrt(Math.max(0.0, full * full - THROW_MPS * THROW_MPS * (1.0 - frac * frac)));
    }

    /** The first of {@code balls} aboard gets to the raised wheels, with margin. False for a NaN battery. */
    public static boolean reachesRaised(int balls, boolean nectar, double batteryV, boolean isUp) {
        return balls <= RAISED_MAX_BALLS
                && throwMps(balls, batteryV) >= (nectar ? RAISE_NECTAR_MPS : RAISE_POLLEN_MPS) - (isUp ? RAISED_SLACK_MPS : 0.0);
    }

    /** False: do not fire. The lift goes down for a score (see {@code LiftMachine}), which speeds the feed up. */
    public boolean reaches(double liftM, double frac, int balls, boolean nectar) {
        boolean up = raised(liftM);
        return speed(up, frac) >= params.feedMinMps && (!up || reachesRaised(balls, nectar, 12.0 * frac, true));
    }

    /** Added to the measured command-to-release time, which is taken with the lift down and no sag (s). */
    public double lateS(boolean raised, double frac) {
        return climbS(raised, frac) - climbS(false, 1.0);
    }

    /** The throw less gravity over the climb, with no drag (m/s): the defaults until the feed speeds are measured. */
    static double noDragMps(boolean raised) {
        double climb = CLIMB_M + (raised ? QbConfig.Lift.TRAVEL_M : 0.0);
        return Math.sqrt(Math.max(0.0, THROW_MPS * THROW_MPS - 2.0 * 9.80665 * climb));
    }

    private double climbS(boolean raised, double frac) {
        double climb = CLIMB_M + (raised ? QbConfig.Lift.TRAVEL_M : 0.0);
        return 2.0 * climb / (THROW_MPS * frac + speed(raised, frac));
    }

    public static boolean raised(double liftM) {
        return liftM > RAISED_ABOVE_M;
    }
}
