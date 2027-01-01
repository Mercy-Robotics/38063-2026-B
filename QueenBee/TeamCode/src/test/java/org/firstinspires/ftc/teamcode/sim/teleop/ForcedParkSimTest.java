package org.firstinspires.ftc.teamcode.sim.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.core.KineticPort;
import org.firstinspires.ftc.teamcode.nav.avoid.StaticKeepOuts;
import org.firstinspires.ftc.teamcode.sim.Scenarios;
import org.firstinspires.ftc.teamcode.sim.ball.Referee;
import org.firstinspires.ftc.teamcode.sim.world.Arena;
import org.firstinspires.ftc.teamcode.sim.world.SimAgent;
import org.firstinspires.ftc.teamcode.teleop.Assists;
import org.firstinspires.ftc.teamcode.teleop.ForcedPark;
import org.junit.Before;
import org.junit.Ignore;
import org.junit.Rule;
import org.junit.Test;
import org.junit.rules.ExternalResource;

import java.io.IOException;
import java.util.Locale;

/** The driver never parks and pushes the sticks from 0:15; the forced park must still end the match parked and still. */
public class ForcedParkSimTest {
    static final long SEED = 5201L;
    /** Robot side (18 in, R102): two robots whose centers are closer than this overlap whatever their headings. */
    static final double SIDE_M = 18.0 * 0.0254;
    /** The most a push may do: speed (m/s) and drive power. */
    private static final double CONTACT_MAX_MPS = 0.3;
    private static final double PUSH_POWER = 0.4;
    private static final double NEVER = Double.NEGATIVE_INFINITY;

    @Rule
    public final ExternalResource calibration = SimCalibration.rule();

    @Before
    public void calibrateTheWallLasers() {
        SimCalibration.wallLasers();
    }

    /** The last {@link #play} told the driver to park: the position was not trusted at the takeover. */
    private static boolean refused;
    /** The park states of the last {@link #play}, for the failure message. */
    private static final StringBuilder TRAIL = new StringBuilder();

    private static TeleOpRun park(Scenarios.ParkFrom from) throws IOException {
        TeleOpRun run = play(from, 0);
        parked(run);
        assertTrue(run.name + ": shovel not stowed", run.world.shovelAlphaDeg() > 170.0);
        return run;
    }

    /** The whole TeleOp; the robot never overlaps a robot that is not to be pushed. */
    private static TeleOpRun play(Scenarios.ParkFrom from, int preload) throws IOException {
        return play(from, preload, SEED + (from == Scenarios.ParkFrom.OPPONENT_ON_SPOT ? 2 : from.ordinal()));
    }

    private static TeleOpRun play(Scenarios.ParkFrom from, int preload, long seed) throws IOException {
        TeleOpRun run = Scenarios.teleopEndgamePark(from, seed, preload, KineticPort.NONE);
        final double[] partner = Scenarios.partnerSpot();
        final boolean[] touched = {false};
        refused = false;
        run.perLoop(() -> refused |= run.runner.robot.teleop().intent().forcedPark().state()
                == ForcedPark.State.UNAVAILABLE);
        TRAIL.setLength(0);
        final String[] last = {""};
        run.perLoop(() -> {
            String now = run.runner.robot.teleop().intent().forcedPark().state() + " pose "
                    + Assists.poseBlock(run.runner.robot.state()) + " lift " + run.sup().lift;
            if (run.leftS() < 32.0 && !now.equals(last[0])) {
                last[0] = now;
                TRAIL.append(String.format(Locale.ROOT, "%n%.2f s left: %s at (%.3f, %.3f) m, %.1f deg", run.leftS(), now,
                        run.x(), run.y(), StrictMath.toDegrees(run.heading())));
            }
        });
        if (from == Scenarios.ParkFrom.OPPONENT_ON_SPOT) {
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
        assertTrue(run.name + ": not parked" + TRAIL + "\n" + run.balls.referee().report(run.name, run.balls),
                run.balls.referee().parked);
        still(run);
    }

    private static void still(TeleOpRun run) {
        Referee ref = run.balls.referee();
        String rep = ref.report(run.name, run.balls);
        assertEquals(run.name + ": moving or powered after 0:00" + TRAIL + "\n" + rep, 0, ref.fouls(Referee.Rule.G404));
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

    /**
     * Balls aboard: the shovel parks at GATE, the closed mouth, and not at STOW. A driver who leans on a wall until the
     * Pinpoint and the IMU disagree gets "position unknown, park now" and no blind drive.
     */
    @Test
    public void withBallsAboard() throws IOException {
        int parks = 0;
        for (long seed = SEED; seed < SEED + 4; seed++) {
            TeleOpRun run = play(Scenarios.ParkFrom.FAR_SPOT, 2, seed);
            if (refused) {
                still(run);
            } else {
                parked(run);
                parks++;
            }
        }
        assertTrue("refusals are the exception: " + parks + " of 4 parked", parks >= 3);
        parked(play(Scenarios.ParkFrom.LIFT_UP, 2));
    }

    /** The end of a run with a partner in the zone, and what the contact was like. */
    private static final class Push {
        TeleOpRun run;
        SimAgent partner;
        /** The hardest hit: closing speed (m/s). */
        double maxMps;
        double maxPower;
        double touchS;
        /** Touching with the drive powered (s). */
        double pushedS;
        private double lastS;
        double endLeftS;
        double movedM;

        /** How much of our width along the wall is inside the zone (m). */
        double insideM() {
            double half = StaticKeepOuts.HALF_SIDE_M;
            return Math.min(run.y() + half, FieldConfig.ZONE_LOADING_RED_Y_MAX_M)
                    - Math.max(run.y() - half, FieldConfig.ZONE_LOADING_RED_Y_MIN_M);
        }

        @Override
        public String toString() {
            return String.format(java.util.Locale.ROOT, "%s: us (%.3f, %.3f) partner (%.3f, %.3f) moved %.3f m, touch "
                            + "%.2f s, pushed %.2f s, hit %.3f m/s, power %.2f, last touch %.2f s left", run.name,
                    run.x(), run.y(), partner.xM, partner.yM, movedM, touchS, pushedS, maxMps, maxPower, endLeftS);
        }
    }

    /** The driver stands where the webcam sees the zone well before the takeover. */
    private static final DriverPolicy CLOSE_TO_THE_ZONE = new DriverPolicy() {
        @Override
        public String name() {
            return "closeToTheZone";
        }

        @Override
        public void init(TeleOpRun run) {
        }

        @Override
        public void decide(TeleOpRun run) {
            double[] p = Scenarios.partnerSpot();
            run.driveTo(p[0] + 0.7, p[1], Math.PI, 0.5);
        }
    };

    /**
     * The whole TeleOp with a braked partner {@code dyM} off the zone's middle, which leaves at {@code leaveLeftS}. Not
     * seen early, the partner first shows about 3.5 s before 0:00.
     */
    private static Push push(boolean seenEarly, double dyM, double brakeG, double leaveLeftS, long seed)
            throws IOException {
        Push p = new Push();
        TeleOpRun run = Scenarios.teleopEndgamePark(Scenarios.ParkFrom.PARTNER_ON_SPOT, seed, 0, KineticPort.NONE);
        Arena arena = Arena.of(run.world);
        p.run = run;
        p.partner = arena.agent(0);
        p.partner.yM += dyM;
        p.partner.brakeG = brakeG;
        final double y0 = p.partner.yM;
        run.perLoop(() -> {
            if (seenEarly && run.leftS() <= 15.0) {
                run.override(CLOSE_TO_THE_ZONE);
            }
            if (run.leftS() <= leaveLeftS) {
                p.partner.brakeG = 0.0;
                p.partner.policy = (self, w, t, out) -> out[1] = self.yM > 1.6 ? -1.0 : 0.0;
            }
            if (arena.touchingUs(p.partner)) {
                p.maxMps = arena.partnerImpactMps;
                p.touchS = arena.partnerContactS;
                p.endLeftS = run.leftS();
                ForcedPark f = run.runner.robot.teleop().intent().forcedPark();
                double power = Math.hypot(f.forward(), f.left());
                if (f.state() == ForcedPark.State.PUSHING) {
                    p.maxPower = Math.max(p.maxPower, power);
                }
                p.pushedS += power > 0.1 ? p.lastS - run.leftS() : 0.0;
            }
            p.lastS = run.leftS();
        });
        run.init(Scenarios.TELEOP_INIT_S);
        run.start();
        run.playToEnd();
        run.writeReport();
        p.movedM = p.partner.yM - y0;
        still(run);
        return p;
    }

    /** Gentle, and the partner moved only as far as our footprint needs, still well inside the zone. */
    private static void gentle(Push p) {
        assertTrue("contact speed: " + p, p.maxMps <= CONTACT_MAX_MPS);
        assertTrue("drive power: " + p, p.maxPower <= PUSH_POWER + 1e-9);
        assertTrue("pushing under the 3 s of a PIN: " + p, p.pushedS < 3.0);
        double half = p.partner.halfSideM;
        assertTrue("the partner stays parked: " + p, p.partner.yM + half > FieldConfig.ZONE_LOADING_RED_Y_MIN_M + 0.2
                && p.partner.yM - half < FieldConfig.ZONE_LOADING_RED_Y_MAX_M - 0.2);
    }

    @Test
    public void withAPartnerOnTheChosenSpot() throws IOException {
        double most = 0.0;
        for (long seed = SEED; seed < SEED + 4; seed++) {
            Push p = push(true, 0.0, Scenarios.PARKED_BRAKE_G, NEVER, seed);
            parked(p.run);
            gentle(p);
            assertTrue("touched the partner: " + p, p.touchS > 0.0);
            assertTrue("well inside the zone: " + p, p.insideM() > 0.06);
            assertTrue("moved it only slightly: " + p, Math.abs(p.movedM) < 0.15);
            most = Math.max(most, Math.abs(p.movedM));
        }
        assertTrue("the push moves a partner that is in the way: " + most, most > 0.05);
    }

    @Test
    public void aPartnerSeenLateStillLeavesAParkAndAStopInTime() throws IOException {
        for (long seed = SEED; seed < SEED + 4; seed++) {
            Push p = push(false, 0.0, Scenarios.PARKED_BRAKE_G, NEVER, seed);
            parked(p.run);
            gentle(p);
        }
    }

    @Test
    public void aPartnerOffTheMiddleIsPassedOnItsRoomierSide() throws IOException {
        for (int side = -1; side <= 1; side += 2) {
            Push p = push(true, side * 0.07, Scenarios.PARKED_BRAKE_G, NEVER, SEED);
            parked(p.run);
            gentle(p);
            assertTrue("the roomier side: " + p, side * (p.partner.yM - p.run.y()) > SIDE_M - 0.02);
            assertTrue("well inside the zone: " + p, p.insideM() > 0.06);
        }
    }

    @Test
    public void aPartnerThatDoesNotMoveEndsThePush() throws IOException {
        Push p = push(true, 0.0, 2.0, NEVER, SEED);
        parked(p.run);
        gentle(p);
        assertTrue("touched the partner: " + p, p.touchS > 0.0);
        assertTrue("it did not move: " + p, Math.abs(p.movedM) < 0.02);
        assertTrue("as far in as the partner allows: " + p, p.insideM() > 0.04);
        assertTrue("the push ended early: " + p, p.pushedS < 1.5);
    }

    @Test
    public void aPartnerThatLeavesIsNotTouched() throws IOException {
        Push p = push(true, 0.0, Scenarios.PARKED_BRAKE_G, 6.0, SEED);
        parked(p.run);
        assertEquals("no contact: " + p, 0.0, p.touchS, 0.0);
        assertTrue("well inside the zone: " + p, p.insideM() > 0.06);
    }

    @Test
    public void aPartnerThatLeavesRoomIsNotTouched() throws IOException {
        for (int side = -1; side <= 1; side += 2) {
            for (long seed = SEED; seed < SEED + 4; seed++) {
                Push p = push(true, side * 0.2, Scenarios.PARKED_BRAKE_G, NEVER, seed);
                parked(p.run);
                assertEquals("no contact: " + p, 0.0, p.touchS, 0.0);
                assertEquals("not moved: " + p, 0.0, p.movedM, 1e-6);
            }
        }
    }

    /** Seed 5204: a track at the wall edge hid the opponent's other track, and the park drove into it. */
    @Test
    public void aWallEdgeTrackDoesNotHideTheOpponent() throws IOException {
        play(Scenarios.ParkFrom.OPPONENT_ON_SPOT, 0, 5204);
    }

    @Test
    public void withAnOpponentInTheZoneItStandsBesideIt() throws IOException {
        TeleOpRun run = play(Scenarios.ParkFrom.OPPONENT_ON_SPOT, 0);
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
