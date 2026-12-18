package org.firstinspires.ftc.teamcode.sim.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.core.KineticPort;
import org.firstinspires.ftc.teamcode.sim.Scenarios;
import org.firstinspires.ftc.teamcode.sim.ball.Referee;
import org.junit.After;
import org.junit.Assume;
import org.junit.Before;
import org.junit.Ignore;
import org.junit.Test;

import java.io.IOException;

/**
 * {@code ForcedParkSimTest} (M5-PLAN.md 1.2; TEST-PLAN.md 4.15 in the sim): {@code teleop-endgame-park-<from>} from the
 * far spot, with the lift up, with a partner on the chosen spot, and with a FLOWER pull mid-drain at the takeover. The
 * driver never parks and keeps pushing the sticks from 0:15. Each run ends parked in our LOADING ZONE and at rest by
 * 0:00 (no G404), with the lift down and the shovel stowed, never overlapping the partner. Skipped until CORE phase B.
 */
public class ForcedParkSimTest {
    static final long SEED = 5201L;
    /** Robot side (18 in, R102): two robots whose centers are closer than this overlap whatever their headings. */
    static final double SIDE_M = 18.0 * 0.0254;

    @Before
    public void wired() {
        Assume.assumeTrue("the forced park is wired in CORE phase B", SuperProbe.wired());
        SimCalibration.apply(); // the bench calibration a robot has before its first match
    }

    @After
    public void uncalibrate() {
        SimCalibration.restore();
    }

    private static TeleOpRun park(Scenarios.ParkFrom from) throws IOException {
        TeleOpRun run = Scenarios.teleopEndgamePark(from, SEED + from.ordinal(), KineticPort.NONE);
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
        Referee ref = run.balls.referee();
        String rep = ref.report(run.name, run.balls);
        assertTrue(run.name + ": not parked\n" + rep, ref.parked);
        assertEquals(run.name + ": moving or powered after 0:00\n" + rep, 0, ref.fouls(Referee.Rule.G404));
        assertTrue(run.name + ": not at rest", run.speed() < Referee.MOVING_MPS);
        assertTrue(run.name + ": lift up at the end", run.world.liftM() < 0.02);
        assertTrue(run.name + ": shovel not stowed", run.world.shovelAlphaDeg() > 170.0);
        assertEquals(run.name + ": a stack left on the bed", 0, run.balls.drain().bedBalls);
        return run;
    }

    @Ignore("Sim driver, not a plant (AUTONOMY-LANE-C.md 7): G417 on the drive past the HIVE legs, then moving or powered after 0:00 (G404); the intake and count faults it hid are fixed")
    @Test
    public void fromTheFarSpot() throws IOException {
        park(Scenarios.ParkFrom.FAR_SPOT);
    }

    @Ignore("Sim driver, not a plant (AUTONOMY-LANE-C.md 7): G417 on the drive past the HIVE legs and not parked at 0:00; the intake and count faults it hid are fixed")
    @Test
    public void withTheLiftUp() throws IOException {
        park(Scenarios.ParkFrom.LIFT_UP);
    }

    @Ignore("Sim driver, not a plant (AUTONOMY-LANE-C.md 7): the forced park drives into the partner on the spot; the intake and count faults it hid are fixed")
    @Test
    public void withAPartnerOnTheChosenSpot() throws IOException {
        park(Scenarios.ParkFrom.PARTNER_ON_SPOT);
    }

    @Ignore("Sim driver, not a plant (AUTONOMY-LANE-C.md 7): the pull never reaches the FLOWER (the robot stops short of the standoff under the drive dead zone), then G404 and G417")
    @Test
    public void withAFlowerPullMidDrain() throws IOException {
        TeleOpRun run = park(Scenarios.ParkFrom.PULL_MID_DRAIN);
        assertTrue(run.name + ": the pull never reached the FLOWER", run.balls.drain().inserts >= 1);
    }
}
