package org.firstinspires.ftc.teamcode.sim.world;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.sim.SimWorld;
import org.firstinspires.ftc.teamcode.sim.ball.Ball;
import org.firstinspires.ftc.teamcode.sim.ball.BallWorld;

/**
 * DONOR (AUTONOMY.md 11.1, partner preset P6): stages its 4 pre-loads on the tiles touching it (manual G304.G: the robot
 * touches exactly 4 pre-loads), holds still while our robot takes them, then leaves and parks along a {@link Scripted}
 * route. The staged row runs along one face of the robot, from the corner nearest the wall outward, each ball touching
 * that face, the first one touching the wall too (the world-record partner's row along its audience-side face).
 * Deterministic: the staging and the route are fixed; no randomness.
 */
public final class Donor implements AgentPolicy, Arena.Setup {
    /** Pre-loads staged (manual G304.G). */
    public static final int PRELOADS = 4;
    /** Gap between staged balls (m): touching, plus a hair so they start at rest. */
    public static final double GAP_M = 0.0005;

    /** The face the row runs along, in the robot frame: 0 front, 1 left, 2 back, 3 right. */
    public final int face;
    /** The row starts at this end of the face: +1 toward the robot-frame +x or +y end, -1 the other. */
    public final int startEnd;
    /** Match time it starts its route (s); it holds still before. */
    public final double leaveS;
    private final Scripted route;
    /** Staged balls' ids (-1 when not staged). */
    public final int[] staged = {-1, -1, -1, -1};

    public Donor(int face, int startEnd, double leaveS, Scripted route) {
        this.face = face;
        this.startEnd = startEnd;
        this.leaveS = leaveS;
        this.route = route;
    }

    /**
     * The world-record partner (research route, section 1 and 2) [est from video]: against the alliance wall a little
     * rear of the alliance-wall FLOWER, facing the field, the 4 pre-loads in a row along its audience-side face from the
     * wall outward; still until 26 s, then along the alliance wall into the LOADING ZONE by 29 s. Returns the policy;
     * {@link #recordStart} gives the start pose.
     */
    public static Donor recordPartner(boolean red) {
        double[] p = recordStart(red);
        double s = FieldConfig.FIELD_SIZE_M;
        double parkY = red ? 2.75 : s - 2.75;
        Scripted route = Scripted.of(new double[][]{
                {26.0, p[0], p[1], p[2]},
                {29.0, p[0], parkY, p[2]}});
        // the audience-side face is the robot's right face facing +x on red (y decreasing), and on blue too (half turn)
        return new Donor(3, -1, 26.0, route);
    }

    /** The world-record partner's start pose (x, y m, heading rad) [est from video]. */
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
        // face normal and the along-face axis in the robot frame
        double nx;
        double ny;
        double ax;
        double ay;
        switch (face) {
            case 0:
                nx = 1.0;
                ny = 0.0;
                ax = 0.0;
                ay = 1.0;
                break;
            case 1:
                nx = 0.0;
                ny = 1.0;
                ax = 1.0;
                ay = 0.0;
                break;
            case 2:
                nx = -1.0;
                ny = 0.0;
                ax = 0.0;
                ay = 1.0;
                break;
            default:
                nx = 0.0;
                ny = -1.0;
                ax = 1.0;
                ay = 0.0;
                break;
        }
        for (int k = 0; k < PRELOADS; k++) {
            double along = startEnd * (h - r) - startEnd * k * (2.0 * r + GAP_M);
            double lx = nx * (h + r + GAP_M) + ax * along;
            double ly = ny * (h + r + GAP_M) + ay * along;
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
