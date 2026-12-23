package org.firstinspires.ftc.teamcode.sim.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.core.KineticPort;
import org.firstinspires.ftc.teamcode.sim.Scenarios;
import org.firstinspires.ftc.teamcode.sim.ball.Referee;
import org.junit.Before;
import org.junit.Ignore;
import org.junit.Rule;
import org.junit.Test;
import org.junit.rules.ExternalResource;

import java.io.IOException;

/** The driver never parks and pushes the sticks from 0:15; the forced park must still end the match parked and still. */
public class ForcedParkSimTest {
    static final long SEED = 5201L;
    /** Robot side (18 in, R102): two robots whose centers are closer than this overlap whatever their headings. */
    static final double SIDE_M = 18.0 * 0.0254;

    @Rule
    public final ExternalResource calibration = SimCalibration.rule();

    @Before
    public void calibrateTheWallLasers() {
        SimCalibration.wallLasers();
    }

    private static TeleOpRun park(Scenarios.ParkFrom from) throws IOException {
        TeleOpRun run = play(from, 0);
        parked(run);
        assertTrue(run.name + ": shovel not stowed", run.world.shovelAlphaDeg() > 170.0);
        return run;
    }

    /** The whole TeleOp; the robot never overlaps the partner. */
    private static TeleOpRun play(Scenarios.ParkFrom from, int preload) throws IOException {
        TeleOpRun run = Scenarios.teleopEndgamePark(from, SEED + from.ordinal(), preload, KineticPort.NONE);
        final double[] partner = Scenarios.partnerSpot();
        final boolean[] touched = {false};
        if (from == Scenarios.ParkFrom.PARTNER_ON_SPOT) {
            run.perLoop(() -> touched[0] |= Math.hypot(run.x() - partner[0], run.y() - partner[1]) < SIDE_M);
        }
        run.init(Scenarios.TELEOP_INIT_S);
        run.start();
        run.playToEnd();
        run.writeReport();
        assertFalse(run.name + ": drove into the partner on the spot", touched[0]);
        return run;
    }

    private static void parked(TeleOpRun run) {
        assertTrue(run.name + ": not parked\n" + run.balls.referee().report(run.name, run.balls),
                run.balls.referee().parked);
        still(run);
    }

    private static void still(TeleOpRun run) {
        Referee ref = run.balls.referee();
        String rep = ref.report(run.name, run.balls);
        assertEquals(run.name + ": moving or powered after 0:00\n" + rep, 0, ref.fouls(Referee.Rule.G404));
        assertTrue(run.name + ": not at rest", run.speed() < Referee.MOVING_MPS);
        assertTrue(run.name + ": lift up at the end", run.world.liftM() < 0.02);
        assertEquals(run.name + ": a stack left on the bed", 0, run.balls.drain().bedBalls);
    }

    @Test
    public void fromTheFarSpot() throws IOException {
        park(Scenarios.ParkFrom.FAR_SPOT);
    }

    @Test
    public void withTheLiftUp() throws IOException {
        park(Scenarios.ParkFrom.LIFT_UP);
    }

    /** Balls aboard: the shovel parks at GATE, the closed mouth, and not at STOW. */
    @Test
    public void withBallsAboard() throws IOException {
        parked(play(Scenarios.ParkFrom.FAR_SPOT, 2));
        parked(play(Scenarios.ParkFrom.LIFT_UP, 2));
    }

    @Ignore("Geometry: an 18 in partner in the middle of the 23 in zone overlaps all three spots and leaves 6 cm of zone "
            + "on each side, less than the pose and camera error, so the robot stops beside it, just short of the zone")
    @Test
    public void withAPartnerOnTheChosenSpot() throws IOException {
        park(Scenarios.ParkFrom.PARTNER_ON_SPOT);
    }

    @Test
    public void withTheZoneFullItStandsBesideThePartner() throws IOException {
        TeleOpRun run = play(Scenarios.ParkFrom.PARTNER_ON_SPOT, 0);
        still(run);
        double[] p = Scenarios.partnerSpot();
        assertTrue(run.name + ": not beside the partner: " + run.x() + ", " + run.y(),
                Math.abs(run.y() - p[1]) > SIDE_M && Math.hypot(run.x() - p[0], run.y() - p[1]) < 2.0 * SIDE_M);
    }

    @Ignore("Rule: the robot refuses every FLOWER pull in the last 60 s (G418 risk) and a pull ends within 8 s, so none "
            + "can be draining when the forced park takes over")
    @Test
    public void withAFlowerPullMidDrain() throws IOException {
        TeleOpRun run = park(Scenarios.ParkFrom.PULL_MID_DRAIN);
        assertTrue(run.name + ": the pull never reached the FLOWER", run.balls.drain().inserts >= 1);
    }

    @Test
    public void withThePullHeldAtAFlower() throws IOException {
        park(Scenarios.ParkFrom.PULL_MID_DRAIN);
    }
}
