package org.firstinspires.ftc.teamcode.queenbee.logic.flower;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.List;

import org.firstinspires.ftc.teamcode.queenbee.config.QueenBeeConstants.Flower;
import org.firstinspires.ftc.teamcode.queenbee.logic.game.BallType;
import org.firstinspires.ftc.teamcode.queenbee.logic.indexer.BallCounter;
import org.firstinspires.ftc.teamcode.queenbee.logic.intake.VisorHeight;
import org.junit.Test;

/**
 * The FLOWER tool state machine (concept-H.md sections 4 and 5) run against a simulated robot: servo feedback missing (timers
 * stand in), visor confirmed, S3 reading the seat and the pull, and S1 counting each pulled POLLEN a little after RELIEF.
 */
public class FlowerToolTest {
    private static final double DT = 0.01;

    /** A tiny simulator around one FlowerTool. */
    private static final class Sim {
        final BallCounter counter = new BallCounter();
        final FlowerTool tool = new FlowerTool(counter);
        final FlowerTool.Inputs in = new FlowerTool.Inputs();
        final List<FlowerTool.State> visited = new ArrayList<>();
        double t;
        boolean feedS1 = true;
        double s1DelaySec = 0.15;
        double s3SeatMm = 159.0;
        double s3CheckMm = 159.0;
        double s3PullMm = 100.0;
        private double pendingSince = Double.NaN;

        Sim() {
            in.runHeld = true;
            in.seatDistanceMm = 100.0;
            in.timeLeftSec = 120.0;
            in.visorClosed = true;
            in.visorAtFlower = true;
        }

        void step() {
            t += DT;
            counter.update(t);
            FlowerTool.State s = tool.state();
            in.s3Mm = s == FlowerTool.State.PULL ? s3PullMm : s == FlowerTool.State.SEAT ? s3SeatMm : s3CheckMm;
            tool.update(in, t);
            if (visited.isEmpty() || visited.get(visited.size() - 1) != tool.state()) {
                visited.add(tool.state());
            }
            if (feedS1 && counter.flowerTokenPending()) {
                if (Double.isNaN(pendingSince)) {
                    pendingSince = t;
                } else if (t - pendingSince >= s1DelaySec) {
                    counter.onS1Entry(BallType.POLLEN, true, false, t);
                    pendingSince = Double.NaN;
                }
            }
        }

        /** Runs until the tool is back in STOWED after leaving it (or the time runs out). */
        void runToStow(double maxSec) {
            boolean left = false;
            double end = t + maxSec;
            while (t < end) {
                step();
                if (tool.state() != FlowerTool.State.STOWED) {
                    left = true;
                } else if (left) {
                    return;
                }
            }
        }

        void runUntil(FlowerTool.State s, double maxSec) {
            double end = t + maxSec;
            while (t < end && tool.state() != s) {
                step();
            }
        }
    }

    @Test
    public void fourRoundsFromEmptyThenStows() {
        Sim sim = new Sim();
        sim.runToStow(20.0);
        assertEquals(FlowerTool.State.STOWED, sim.tool.state());
        assertEquals(4, sim.tool.pulls());
        assertEquals(4, sim.counter.held());
        assertEquals(4, sim.counter.limitCount());
        assertEquals("4 held", sim.tool.reason());
        assertFalse(sim.counter.suspect());
        // Order of the first round.
        List<FlowerTool.State> v = sim.visited;
        assertEquals(FlowerTool.State.DEPLOY, v.get(0));
        assertEquals(FlowerTool.State.VISOR_UP, v.get(1));
        assertEquals(FlowerTool.State.SEAT, v.get(2));
        assertEquals(FlowerTool.State.SWING_OUT, v.get(3));
        assertEquals(FlowerTool.State.CHECK, v.get(4));
        assertEquals(FlowerTool.State.BOLT_IN, v.get(5));
        assertEquals(FlowerTool.State.PULL, v.get(6));
        assertEquals(FlowerTool.State.RELIEF, v.get(7));
        assertEquals(FlowerTool.State.HANDOFF, v.get(8));
        assertEquals(FlowerTool.State.RETURN, v.get(9));
    }

    @Test
    public void withThreeHeldOnlyOnePull() {
        Sim sim = new Sim();
        sim.counter.seed(BallType.POLLEN, BallType.POLLEN, BallType.POLLEN);
        sim.runToStow(20.0);
        assertEquals(1, sim.tool.pulls());
        assertEquals(4, sim.counter.held());
    }

    @Test
    public void doesNotDeployAtFourHeld() {
        Sim sim = new Sim();
        sim.counter.seed(BallType.POLLEN, BallType.POLLEN, BallType.POLLEN, BallType.POLLEN);
        for (int i = 0; i < 20; i++) {
            sim.step();
        }
        assertEquals(FlowerTool.State.STOWED, sim.tool.state());
        assertEquals("4 held (G407)", sim.tool.reason());
    }

    @Test
    public void lockedInTheLastMinuteUnlessManual() {
        Sim sim = new Sim();
        sim.in.timeLeftSec = 59.0;
        for (int i = 0; i < 20; i++) {
            sim.step();
        }
        assertEquals(FlowerTool.State.STOWED, sim.tool.state());
        assertEquals("1:00 left (G410)", sim.tool.reason());

        Sim manual = new Sim();
        manual.in.timeLeftSec = 59.0;
        manual.in.manual = true;
        manual.step();
        assertEquals(FlowerTool.State.DEPLOY, manual.tool.state());
    }

    @Test
    public void reachingTheLastMinuteMidLoopAborts() {
        Sim sim = new Sim();
        sim.runUntil(FlowerTool.State.PULL, 5.0);
        sim.in.timeLeftSec = 59.9;
        sim.step();
        assertEquals(FlowerTool.State.ABORT, sim.tool.state());
        assertEquals("1:00 left (G410)", sim.tool.reason());
        sim.runToStow(5.0);
        assertEquals(FlowerTool.State.STOWED, sim.tool.state());
    }

    @Test
    public void noS3FollowRetriesOnceThenStows() {
        Sim sim = new Sim();
        sim.s3PullMm = 159.0;  // S3 never sees the ball come down
        sim.runToStow(20.0);
        assertEquals(2, sim.tool.pulls());
        assertEquals("no S3 follow", sim.tool.reason());
        assertEquals(0, sim.counter.limitCount());
    }

    @Test
    public void missingS1EntryExpiresTheTokenAndStowsWithTheCountHigh() {
        Sim sim = new Sim();
        sim.feedS1 = false;
        sim.runToStow(20.0);
        assertEquals(FlowerTool.State.STOWED, sim.tool.state());
        assertEquals("no S1 entry within 1.0 s", sim.tool.reason());
        assertTrue(sim.counter.suspect());
        assertTrue(sim.counter.limitCount() >= 1);
        assertEquals(0, sim.counter.held());
    }

    @Test
    public void shortS3ReadingAbortsAsNectar() {
        Sim sim = new Sim();
        sim.s3CheckMm = 145.0;
        sim.runToStow(10.0);
        assertEquals(0, sim.tool.pulls());
        assertEquals("short S3 reading (NECTAR?)", sim.tool.reason());
    }

    @Test
    public void emptyFlowerStows() {
        Sim sim = new Sim();
        sim.s3CheckMm = 200.0;
        sim.runToStow(10.0);
        assertEquals("FLOWER empty", sim.tool.reason());
    }

    @Test
    public void webcamNectarAbortsTheLoop() {
        Sim sim = new Sim();
        sim.runUntil(FlowerTool.State.CHECK, 5.0);
        sim.in.webcamNectarAtFlower = true;
        sim.step();
        assertEquals(FlowerTool.State.ABORT, sim.tool.state());
        assertEquals("NECTAR seen at the FLOWER", sim.tool.reason());
    }

    @Test
    public void releasingTheControlStowsAndNeedsANewPress() {
        Sim sim = new Sim();
        sim.runUntil(FlowerTool.State.CHECK, 5.0);
        sim.in.runHeld = false;
        sim.runToStow(5.0);
        assertEquals(FlowerTool.State.STOWED, sim.tool.state());
        assertEquals("released", sim.tool.reason());

        // A finished run does not redeploy while the control stays held.
        Sim held = new Sim();
        held.counter.seed(BallType.POLLEN, BallType.POLLEN, BallType.POLLEN);
        held.runToStow(20.0);
        held.counter.applyShotWindow(2, 2);
        for (int i = 0; i < 20; i++) {
            held.step();
        }
        assertEquals(FlowerTool.State.STOWED, held.tool.state());
    }

    @Test
    public void boomWaitsForAClosedVisor() {
        Sim sim = new Sim();
        sim.in.visorClosed = false;
        sim.step();
        assertEquals(FlowerTool.State.DEPLOY, sim.tool.state());
        for (int i = 0; i < 20; i++) {
            sim.step();
            assertEquals(Flower.STOW_DEG, sim.tool.swingCommandDeg(), 1e-9);
            assertEquals(FlowerTool.Bolt.POST_UP, sim.tool.bolt());
        }
        sim.runToStow(2.0);
        assertEquals("visor not closed", sim.tool.reason());
    }

    @Test
    public void visorAtFlowerHeightAndRollerOnlyInTheHandoffWindow() {
        Sim sim = new Sim();
        sim.runUntil(FlowerTool.State.PULL, 5.0);
        assertEquals(VisorHeight.FLOWER, sim.tool.visorRequest());
        assertFalse(sim.tool.rollerOn());
        sim.runUntil(FlowerTool.State.RELIEF, 2.0);
        sim.step();
        assertTrue(sim.tool.rollerOn() || sim.tool.state() == FlowerTool.State.HANDOFF);
    }

    @Test
    public void atFourTheVisorWaitsForTheLastS1Entry() {
        Sim sim = new Sim();
        sim.counter.seed(BallType.POLLEN, BallType.POLLEN, BallType.POLLEN);
        sim.s1DelaySec = 0.9;  // S1 confirms the 4th pulled POLLEN late
        sim.runUntil(FlowerTool.State.RELIEF, 10.0);
        sim.step();  // the RELIEF entry adds the token
        assertTrue(sim.counter.flowerTokenPending());
        // Until S1 counts it, the visor stays at FLOWER height and the roller runs; the tool never closes the visor on it.
        while (sim.counter.flowerTokenPending()) {
            sim.step();
            assertEquals(VisorHeight.FLOWER, sim.tool.visorRequest());
            FlowerTool.State s = sim.tool.state();
            if (s == FlowerTool.State.CHECK || s == FlowerTool.State.ABORT || s == FlowerTool.State.RETURN) {
                assertTrue(sim.tool.rollerOn());
            }
        }
        assertEquals(4, sim.counter.held());
        sim.runToStow(5.0);
        assertEquals(FlowerTool.State.STOWED, sim.tool.state());
        assertEquals("4 held", sim.tool.reason());
        assertFalse(sim.counter.suspect());
    }

    @Test
    public void releasingRightAfterAPullKeepsTheRollerOnUntilS1CountsTheBall() {
        Sim sim = new Sim();
        sim.s1DelaySec = 0.6;
        sim.runUntil(FlowerTool.State.RELIEF, 10.0);
        sim.step();
        sim.in.runHeld = false;
        sim.step();
        assertEquals(FlowerTool.State.ABORT, sim.tool.state());
        int closedWhilePending = 0;
        while (sim.counter.flowerTokenPending()) {
            sim.step();
            if (sim.tool.visorRequest() == VisorHeight.CLOSED) {
                closedWhilePending++;
            }
        }
        assertEquals(0, closedWhilePending);
        assertEquals(1, sim.counter.held());
        sim.runToStow(5.0);
        assertEquals(FlowerTool.State.STOWED, sim.tool.state());
    }

    @Test
    public void notWithin300MmOfASeatDoesNotDeploy() {
        Sim sim = new Sim();
        sim.in.seatDistanceMm = 400.0;
        sim.step();
        assertEquals(FlowerTool.State.STOWED, sim.tool.state());
        assertEquals("not within 300 mm of a FLOWER seat", sim.tool.reason());
    }
}
