package org.firstinspires.ftc.teamcode.sim.world;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.sim.SimWorld;
import org.firstinspires.ftc.teamcode.sim.ball.Ball;
import org.firstinspires.ftc.teamcode.sim.ball.BallWorld;

/**
 * Stages its 4 pre-loads in a row on the tiles along its right face, from the alliance wall outward (G304.G: the robot
 * touches exactly 4), holds still while our robot takes them, then leaves and parks along a {@link Scripted} route.
 */
public final class Donor implements AgentPolicy, Arena.Setup {
    public static final int PRELOADS = 4;
    /** Gap between staged balls (m): touching, plus a hair so they start at rest. */
    private static final double GAP_M = 0.0005;

    /** Match time it starts its route; it holds still before. */
    private final double leaveS;
    private final Scripted route;
    /** Staged balls' ids (-1 when not staged). */
    public final int[] staged = {-1, -1, -1, -1};

    private Donor(double leaveS, Scripted route) {
        this.leaveS = leaveS;
        this.route = route;
    }

    /**
     * The world-record partner, estimated from video: against the alliance wall a little rear of its FLOWER, facing the
     * field, still until 26 s, then along the wall into the LOADING ZONE by 29 s. It starts at {@link #recordStart}.
     */
    public static Donor recordPartner(boolean red) {
        double[] p = recordStart(red);
        double s = FieldConfig.FIELD_SIZE_M;
        double parkY = red ? 2.75 : s - 2.75;
        Scripted route = Scripted.of(new double[][]{
                {26.0, p[0], p[1], p[2]},
                {29.0, p[0], parkY, p[2]}});
        return new Donor(26.0, route);
    }

    /** The world-record partner's start pose (x, y m, heading rad). */
    public static double[] recordStart(boolean red) {
        double half = SimAgent.MAX_HALF_SIDE_M;
        double x = half + 0.002;
        double y = 1.72;
        double h = 0.0;
        if (!red) {
            double s = FieldConfig.FIELD_SIZE_M;
            x = s - x;
            y = s - y;
            h = StrictMath.PI;
        }
        return new double[]{x, y, h};
    }

    @Override
    public void setup(Arena arena, SimAgent self) {
        BallWorld bw = arena.balls();
        if (bw == null) {
            return;
        }
        double c = StrictMath.cos(self.headingRad);
        double s = StrictMath.sin(self.headingRad);
        double h = self.halfSideM;
        double r = 0.5 * FieldConfig.PIECE_POLLEN_DIAMETER_M;
        for (int k = 0; k < PRELOADS; k++) {
            double lx = -(h - r) + k * (2.0 * r + GAP_M);
            double ly = -(h + r + GAP_M);
            double x = self.xM + c * lx - s * ly;
            double y = self.yM + s * lx + c * ly;
            Ball b = bw.spawn(Ball.POLLEN, self.red ? Alliance.RED : Alliance.BLUE, x, y);
            if (b != null) {
                BallWorld.keepInFieldPhysical(b);
                staged[k] = b.id;
            }
        }
    }

    @Override
    public void command(SimAgent self, SimWorld world, double tS, double[] out) {
        if (tS < leaveS) {
            Steer.hold(out);
            return;
        }
        route.command(self, world, tS, out);
    }
}
