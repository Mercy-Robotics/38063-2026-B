package org.firstinspires.ftc.teamcode.sim.auto;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.game.ParkSpots;
import org.firstinspires.ftc.teamcode.sim.SimWorld;
import org.firstinspires.ftc.teamcode.sim.ball.Ball;
import org.firstinspires.ftc.teamcode.sim.ball.BallWorld;
import org.firstinspires.ftc.teamcode.sim.world.AgentPolicy;
import org.firstinspires.ftc.teamcode.sim.world.Arena;
import org.firstinspires.ftc.teamcode.sim.world.Scripted;
import org.firstinspires.ftc.teamcode.sim.world.SimAgent;
import org.firstinspires.ftc.teamcode.world.PartnerPreset;

/**
 * The red partner of the world-record match (ROUTE.md 7.5), a solid robot: against the red wall between its FLOWER and
 * the LOADING ZONE, its 4 pre-loads on the tiles touching its audience side (G304.G). It stands still until the
 * record's 26 s, by time as a real program does, then parks at the high spot.
 */
final class RecordPartner implements AgentPolicy, Arena.Setup {
    static final PartnerPreset PRESET = PartnerPreset.P6_DONOR;
    static final int PRELOADS = 4;
    /** From the video [est]: 84.5 in from the audience wall. */
    static final double Y_M = 84.5 * 0.0254;
    /**
     * The row's gap to the red wall (m). The record's row touched the wall; our mouth (0.17 m each side of the center)
     * ends 33 mm short of a ball there, as our side plate is on the wall first. -Drowgap=0 stages it as in the record.
     */
    static final double ROW_GAP_M = Double.parseDouble(System.getProperty("rowgap", "0.08"));
    static final double LEAVE_S = 26.0;
    static final double PARK_DRIVE_S = 2.5;
    /** A staged ball this far from its spot is no longer in the row (m). */
    static final double MOVED_M = 0.15;

    private final Ball[] row = new Ball[PRELOADS];
    private final double[] x0 = new double[PRELOADS];
    private final double[] y0 = new double[PRELOADS];
    private double takenS = Double.NaN;
    private double leftS = Double.NaN;
    private Scripted route;
    private double pushedM;
    private double startX;
    private double startY;

    static RecordPartner add(Arena a) {
        RecordPartner p = new RecordPartner();
        a.add(FullMatch.AL == Alliance.RED, true, FullMatch.flip(SimAgent.MAX_HALF_SIDE_M), FullMatch.flip(Y_M),
                FullMatch.flipH(0.0), p);
        return p;
    }

    @Override
    public void setup(Arena arena, SimAgent self) {
        startX = self.xM;
        startY = self.yM;
        double d = FieldConfig.PIECE_POLLEN_DIAMETER_M;
        for (int k = 0; k < PRELOADS; k++) {
            x0[k] = ROW_GAP_M + 0.5 * d + k * (d + 0.0005);
            y0[k] = FullMatch.flip(self.yM) - self.halfSideM - 0.5 * d - 0.0005;
            x0[k] = FullMatch.flip(x0[k]);
            y0[k] = FullMatch.flip(y0[k]);
            row[k] = arena.balls().spawn(Ball.POLLEN, Alliance.RED, x0[k], y0[k]);
            BallWorld.keepInFieldPhysical(row[k]);
        }
    }

    private int inRow() {
        int n = 0;
        for (int k = 0; k < PRELOADS; k++) {
            if (row[k].where == Ball.Where.FLOOR && Math.hypot(row[k].x - x0[k], row[k].y - y0[k]) < MOVED_M) {
                n++;
            }
        }
        return n;
    }

    @Override
    public void command(SimAgent self, SimWorld world, double tS, double[] out) {
        out[0] = 0.0;
        out[1] = 0.0;
        out[2] = 0.0;
        if (route == null) {
            pushedM = Math.max(pushedM, Math.hypot(self.xM - startX, self.yM - startY));
            if (Double.isNaN(takenS) && inRow() == 0) {
                takenS = tS;
            }
            if (tS < LEAVE_S) {
                return;
            }
            double[] p = new double[3];
            ParkSpots.pose(FullMatch.AL, ParkSpots.HIGH, 0, p);
            leftS = tS;
            route = Scripted.of(new double[][]{{tS, self.xM, self.yM, FullMatch.flipH(0.0)}, {tS + PARK_DRIVE_S, p[0], p[1], 0.0}});
        }
        route.command(self, world, tS, out);
    }

    String report() {
        return String.format("PARTNER at the record's place, row %.0f mm off the wall: taken at %.2f s (%d left), pushed %.0f mm,"
                + " left at %.2f s", ROW_GAP_M * 1000, takenS, inRow(), pushedM * 1000, leftS);
    }
}
