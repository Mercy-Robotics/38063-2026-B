package org.firstinspires.ftc.teamcode.sim.ball;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.io.IndexerOutputs;
import org.firstinspires.ftc.teamcode.superstructure.BeamHoles;
import org.firstinspires.ftc.teamcode.superstructure.IndexMachine;
import org.firstinspires.ftc.teamcode.superstructure.SuperState;
import org.junit.Test;

/** The self-run purge on the ball plant: balls with holes at the gate, the lane motor's lag, and its voltage limits. */
public class PurgeBeamTest {
    private static final double DT = 0.02;
    private static final int SUB = 20;
    private static final double TAU_S = 0.05; // the sim's indexer roller (SimWorld)

    /** The lowest count seen from two gate turns with nothing out to the end of the purge and after. */
    private static int lowestCount(int piece, double[] q, double restRoll, double batteryV) {
        double r = 0.5 * (piece == Ball.POLLEN ? FieldConfig.PIECE_POLLEN_DIAMETER_M : FieldConfig.PIECE_NECTAR_DIAMETER_M);
        int full = piece == Ball.POLLEN ? 4 : 3;
        IndexerPath path = new IndexerPath();
        Ball front = null;
        for (int i = 0; i < full; i++) {
            Ball b = new Ball(i);
            b.piece = piece;
            path.preload(b, 0L);
            front = front == null ? b : front;
        }
        GateCrankTruth gate = new GateCrankTruth(1, false);
        IndexMachine m = new IndexMachine();
        SuperState s = new SuperState();
        IndexMachine.In in = new IndexMachine.In();
        m.reset(s);
        in.rollerTicks = 0.0;
        in.countEntry = full;
        double lane = 0.0;
        int low = full;
        int feeds = 0;
        int feedLoops = 0;
        boolean purged = false;
        for (int loop = 0; loop < 400; loop++) {
            double ds = IndexerPath.S2_S - front.s;
            boolean blocked = BeamHoles.blocks(piece, r, q, restRoll + (front.s - IndexerPath.p1(r)) / r, ds);
            in.s2Rising = blocked && !in.s2Blocked;
            in.s2Falling = !blocked && in.s2Blocked;
            in.s2Blocked = blocked;
            in.tS = loop * DT;
            // two gate turns that let nothing out
            if (feedLoops == 0 && feeds < 2 && s.ballStaged && loop % 25 == 0) {
                feeds++;
                feedLoops = 20;
            }
            in.feeding = feedLoops > 0;
            feedLoops = Math.max(0, feedLoops - 1);
            m.update(in, s);
            in.countEntry = -1;
            low = Math.min(low, s.heldCount);
            purged |= !s.countKnown;
            double highV = Math.max(batteryV, 12.0); // IndexerPowerLimit
            double u = Math.max(-IndexerOutputs.MAX_REVERSE_V / highV,
                    Math.min(IndexerOutputs.MAX_FORWARD_V / highV, m.indexerPower()));
            double target = u * batteryV / 12.0 * QbConfig.Indexer.BALL_SPEED_MPS;
            for (int k = 0; k < SUB; k++) {
                double h = DT / SUB;
                lane += (target - lane) * h / (TAU_S + h);
                in.rollerTicks += lane / QbConfig.Indexer.BALL_SPEED_MPS * m.laneFreeTicksPerS * h;
                path.step(h, (long) ((loop * DT + k * h) * 1e9), 0.0, lane, gate, null);
            }
        }
        assertTrue("the purge ran", purged);
        return low;
    }

    @Test
    public void thePurgeNeverEmptiesTheCountWithABallAtTheGate() {
        for (int piece = 0; piece < 2; piece++) {
            double r = 0.5 * (piece == Ball.POLLEN ? FieldConfig.PIECE_POLLEN_DIAMETER_M
                    : FieldConfig.PIECE_NECTAR_DIAMETER_M);
            int cases = 0;
            for (int turn = 0; turn < 60; turn++) {
                double[] q = BeamHoles.turn(turn);
                for (int deg = 0; deg < 360; deg += 2) {
                    double roll = Math.toRadians(deg);
                    if (BeamHoles.blocks(piece, r, q, roll, IndexerPath.S2_S - IndexerPath.p1(r))) {
                        continue;
                    }
                    cases++;
                    for (double batteryV : new double[] {13.8, 11.0}) {
                        assertEquals("piece " + piece + " turn " + turn + " deg " + deg + " at " + batteryV + " V",
                                piece == Ball.POLLEN ? 4 : 3, lowestCount(piece, q, roll, batteryV));
                    }
                }
            }
            assertTrue("rests that read clear, piece " + piece, cases > 50);
        }
    }
}
