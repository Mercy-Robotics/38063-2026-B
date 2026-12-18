package org.firstinspires.ftc.teamcode.sim.world;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.sim.SimWorld;
import org.firstinspires.ftc.teamcode.sim.ball.FieldBalls;

/**
 * Shared set-ups for the arena tests: a physics-only world (no robot code; our chassis idles with its brakes on unless
 * a test moves it), the match-start balls plus loose ones, and the standard three agents (the world-record DONOR
 * partner, a CYCLER opponent, a DEFENDER opponent that parks at our HIVE's audience face from 1:20).
 */
public final class ArenaFixtures {
    public static final double S = FieldConfig.FIELD_SIZE_M;
    /** Our start: against the audience wall, centerward of the red GARDEN (the record robot's start) [est]. */
    public static final double OUR_X = 1.0;
    public static final double OUR_Y = 0.2286 + 0.003;

    private ArenaFixtures() {
    }

    /** A red, balls-on, spread-on world at our start. */
    public static SimWorld world(long seed) {
        return new SimWorld(new SimWorld.Options().seed(seed).balls(true).alliance(Alliance.RED)
                .start(OUR_X, OUR_Y, 0.5 * StrictMath.PI));
    }

    /** Match-start balls (GARDENs) plus {@code loose} balls away from the HIVE. */
    public static void balls(SimWorld w, long seed, int loose) {
        FieldBalls.matchStart(w.balls(), 0);
        FieldBalls.looseAfterAuto(w.balls(), seed, loose);
    }

    /** The standard three agents on an attached arena; returns it. */
    public static Arena standardThree(SimWorld w) {
        Arena a = Arena.attach(w);
        double[] p = Donor.recordStart(true);
        a.add(true, true, p[0], p[1], p[2], Donor.recordPartner(true));
        Cycler c = new Cycler(S - 1.0, S - 1.0, StrictMath.PI, S - 0.25, S - 2.75, StrictMath.PI,
                Arena.TELEOP_START_S, Arena.MATCH_END_S - 6.0);
        a.add(false, false, S - 0.6, S - 0.4, -0.5 * StrictMath.PI, c);
        Defender d = Defender.audienceFace(true, Arena.TELEOP_START_S + 40.0);
        a.add(false, false, S - 1.4, S - 0.24, -0.5 * StrictMath.PI, d);
        return a;
    }

    /** Advances {@code w} to match time {@code tS} in 20 ms chunks (the arena's match start is 0). */
    public static void runTo(SimWorld w, double tS) {
        long end = (long) StrictMath.rint(tS * 1e9);
        while (w.nowNs() < end) {
            w.advanceToNs(Math.min(end, w.nowNs() + 20_000_000L));
        }
    }
}
