package org.firstinspires.ftc.teamcode.sim;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.RobotHooks;
import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.config.QbTuning;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.drive.DriveStep;
import org.firstinspires.ftc.teamcode.drive.LegEnd;
import org.firstinspires.ftc.teamcode.drive.PedroBridge;
import org.firstinspires.ftc.teamcode.io.DriveOutputs;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.localization.RejectReason;
import org.junit.Test;

/**
 * M3 phase B (M3-PLAN G11, G13, G14): {@code Robot} runs {@code LocalizationStep} in step 5. The AUTO hold gives
 * exactly 0 drive power with {@code POSE_HOLD} and makes PedroBridge refuse a path with {@code HOLD}; the localization
 * step's Pinpoint and IMU requests survive step 9's safe defaults; step 15 publishes the estimator every loop. Runs the
 * {@code g00} square in AUTO on the sim. M3 review: a planned turn in place never trips {@code SpinWatchdog} (the bridge
 * reports the turn the path asks for; a control with that turn hidden does trip), and a latched hold that lands mid-leg
 * stops the path and ends the leg HELD.
 */
public class RobotLocWiringTest {
    private static final int INIT_LOOPS = 100;
    private static final int RUN_LOOPS = 400;

    private static final class Rig {
        final SimKineticPort kinetic = new SimKineticPort();
        final RobotHooks hooks = GoldenRuns.hooks(kinetic, null);
        final SquareRoute route = (SquareRoute) hooks.drive;
        final MatchRunner r = new MatchRunner(GoldenRuns.options(), SimTiming.Mode.CHARGED, kinetic, hooks);

        Rig() {
            r.kind(MatchInputs.Kind.AUTO);
            r.phase(MatchInputs.Phase.INIT);
        }
    }

    @Test
    public void theAutoHoldIsExactlyZeroPowerAndRefusesPathsWithHold() {
        Rig g = new Rig();
        for (int i = 0; i < INIT_LOOPS; i++) {
            g.r.loop();
        }
        g.r.phase(MatchInputs.Phase.RUNNING);
        int holdLoops = 0;
        int holdRefusals = 0;
        boolean drove = false;
        for (int i = 0; i < RUN_LOOPS; i++) {
            g.r.loop();
            DriveOutputs d = g.r.robot.outputs().drive;
            if (g.r.robot.state().loc.driveHold) {
                holdLoops++;
                for (int w = 0; w < DriveOutputs.WHEELS; w++) {
                    assertEquals("loop " + i + " wheel " + w + ": a hold is exactly 0 power", 0.0, d.power(w), 0.0);
                }
                assertEquals("loop " + i, DriveOutputs.Source.POSE_HOLD, d.source);
                assertTrue("loop " + i + ": a hold brakes", d.brake);
                if (g.route.bridge.refusal() == PedroBridge.Refusal.HOLD) {
                    holdRefusals++;
                }
            } else if (!d.isZero()) {
                drove = true;
            }
        }
        assertTrue("START holds until the start assert and the heading gate pass", holdLoops > 0);
        assertTrue("PedroBridge refuses a path with HOLD while held", holdRefusals > 0);
        assertTrue("the square drives once the hold clears", drove);
    }

    @Test
    public void theLocalizationRequestsSurviveTheSafeDefaults() {
        Rig g = new Rig();
        boolean settings = false;
        boolean zero = false;
        for (int i = 0; i < INIT_LOOPS + 20; i++) {
            if (i == INIT_LOOPS) {
                g.r.phase(MatchInputs.Phase.RUNNING);
            }
            g.r.loop();
            settings |= g.r.robot.outputs().odometry.requestWriteSettings;
            zero |= g.r.robot.outputs().odometry.requestResetPosAndImu;
        }
        assertTrue("PinpointSetup's settings write reaches the outputs (copied after step 9)", settings);
        assertTrue("GyroGuard's INIT zero reaches the outputs (copied after step 9)", zero);
        assertTrue("fast heading is asked for while AUTO runs", g.r.robot.outputs().imu.fastHeading);
    }

    @Test
    public void stepFifteenPublishesTheEstimatorEveryLoop() {
        Rig g = new Rig();
        int loops = 50;
        for (int i = 0; i < loops; i++) {
            g.r.loop();
        }
        assertEquals("one estimator publish per loop (step 15)", loops, g.kinetic.estimatorCalls);
    }

    /**
     * Turns in place on the spot: legs of a 1 cm path whose heading goes 0 to {@link #TURN_RAD} and back, so the robot
     * turns fast while it hardly translates (SpinWatchdog rule 2's signature). {@code hideTurn} reports no path turn
     * (the M3 bug), the control that proves the turn is long and fast enough to trip.
     */
    private static final class TurnRoute implements DriveStep {
        static final double TURN_RAD = 3.0;
        static final int LEGS = 4;
        final PedroBridge bridge;
        final boolean hideTurn;
        final double x0 = Scenarios.SQUARE_X0;
        final double y0 = Scenarios.SQUARE_Y0;
        int leg = -1;

        TurnRoute(SimKineticPort k, boolean hideTurn) {
            bridge = new PedroBridge(k);
            this.hideTurn = hideTurn;
        }

        @Override
        public void step(Inputs in, RobotState state, LoopContext ctx, DriveOutputs out) {
            if (state.matchPhase == MatchInputs.Phase.RUNNING && state.loopsSinceStart >= SquareRoute.START_LOOP
                    && leg < LEGS) {
                if (leg < 0) {
                    start(0);
                } else if (!bridge.pending()) {
                    LegEnd.State e = bridge.legState();
                    if (e == LegEnd.State.ARRIVED || e == LegEnd.State.TIMED_OUT) {
                        if (leg + 1 < LEGS) {
                            start(leg + 1);
                        } else {
                            leg = LEGS;
                        }
                    }
                }
            }
            bridge.step(in, state, ctx, out);
        }

        private void start(int k) {
            leg = k;
            double h0 = (k % 2 == 0) ? 0.0 : TURN_RAD;
            double h1 = (k % 2 == 0) ? TURN_RAD : 0.0;
            double xa = x0 + 0.01 * (k % 2);
            double xb = x0 + 0.01 * ((k + 1) % 2);
            Path p = PedroRig.line(xa, y0, h0, xb, y0, h1);
            bridge.follow(p, xb, y0, h1, Scenarios.LEG_BUDGET_S);
        }

        @Override
        public boolean following() {
            return bridge.following();
        }

        @Override
        public double headingErrorRad() {
            return bridge.headingErrorRad();
        }

        @Override
        public double pathTurnRadPerS() {
            return hideTurn ? 0.0 : bridge.pathTurnRadPerS();
        }
    }

    /** Runs a turn route in AUTO; returns the robot and its route after {@code runLoops} RUNNING loops. */
    private static MatchRunner turnRun(TurnRoute route, SimKineticPort k, int runLoops, double[] maxRateDps) {
        RobotHooks hooks = new RobotHooks(null, route, null);
        MatchRunner r = new MatchRunner(GoldenRuns.options(), SimTiming.Mode.CHARGED, k, hooks);
        r.kind(MatchInputs.Kind.AUTO);
        r.phase(MatchInputs.Phase.INIT);
        r.loops(INIT_LOOPS);
        r.phase(MatchInputs.Phase.RUNNING);
        for (int i = 0; i < runLoops; i++) {
            r.loop();
            maxRateDps[0] = Math.max(maxRateDps[0], Math.abs(Math.toDegrees(r.world.chassis.omegaRadPerS)));
        }
        return r;
    }

    @Test
    public void aPlannedTurnInPlaceNeverTripsTheSpinWatchdog() {
        // The sim turns 172 deg in under 1 s, so rule 2's window is cut to 0.3 s here (both runs): the control then shows
        // the turn is fast and long enough to trip, and the real run still must not.
        double was = QbTuning.Loc.SPIN_IMU_S;
        QbTuning.Loc.SPIN_IMU_S = 0.3;
        try {
            int loops = 600;
            double[] rate = new double[1];
            SimKineticPort k = new SimKineticPort();
            TurnRoute route = new TurnRoute(k, false);
            MatchRunner r = turnRun(route, k, loops, rate);
            assertTrue("the robot turned in place faster than rule 2's 90 deg/s (" + rate[0] + ")", rate[0] > 90.0);
            assertFalse("a planned turn in place is not a spin", r.robot.localization().spinWatchdog().out().tripped);
            assertTrue("every turn leg was driven (" + route.leg + ")", route.leg >= TurnRoute.LEGS);

            double[] rate2 = new double[1];
            SimKineticPort k2 = new SimKineticPort();
            TurnRoute hidden = new TurnRoute(k2, true);
            MatchRunner c = turnRun(hidden, k2, loops, rate2);
            assertTrue("control: the same turns with the path turn hidden trip rule 2 (the turn is long enough)",
                    c.robot.localization().spinWatchdog().out().tripped);
            assertEquals(RejectReason.SPIN_WATCHDOG, c.robot.state().loc.holdReason);
        } finally {
            QbTuning.Loc.SPIN_IMU_S = was;
        }
    }

    @Test
    public void aLatchedHoldMidLegStopsThePathAndEndsTheLegHeld() {
        Rig g = new Rig();
        g.r.loops(INIT_LOOPS);
        g.r.phase(MatchInputs.Phase.RUNNING);
        int guard = 0;
        while (!(g.route.bridge.active() && g.route.leg() == 1) && guard++ < RUN_LOOPS) {
            g.r.loop();
        }
        assertTrue("the second leg is running", g.route.bridge.active() && g.route.leg() == 1);
        // a latched trip lands mid-leg (as SpinWatchdog or HeadingCheck would raise it)
        g.r.robot.localization().signals().latchHold(RejectReason.SPIN_WATCHDOG);
        long started = g.route.bridge.pathsStarted();
        for (int i = 0; i < 100; i++) {
            g.r.loop();
            DriveOutputs d = g.r.robot.outputs().drive;
            for (int w = 0; w < DriveOutputs.WHEELS; w++) {
                assertEquals("loop " + i + " wheel " + w + ": a hold is exactly 0 power", 0.0, d.power(w), 0.0);
            }
            assertTrue(g.r.robot.state().loc.holdLatched);
        }
        assertEquals("the leg ended HELD", LegEnd.State.HELD, g.route.bridge.legState());
        assertFalse("the follower stopped", g.route.bridge.active());
        assertFalse("not following any more", g.route.following());
        assertEquals("no new path starts", started, g.route.bridge.pathsStarted());
        assertEquals(1L, g.route.bridge.heldStops());
    }

    /**
     * Findings 3 and 4: a Pinpoint restart mid-route (1 s, pose back at 0) blocks paths while it is lost, then until trust
     * is LOCKED or COASTING and the SUSPECT heading is confirmed; every blocked loop is exactly 0 power, no path starts,
     * and the block never latches: it ends (or stands) only for a loss reason.
     */
    @Test
    public void aPinpointRestartBlocksPathsUntilTrustAndHeadingComeBack() {
        Rig g = new Rig();
        g.r.loops(INIT_LOOPS);
        g.r.phase(MatchInputs.Phase.RUNNING);
        int guard = 0;
        while (!(g.route.bridge.active() && g.route.leg() == 1) && guard++ < RUN_LOOPS) {
            g.r.loop();
        }
        g.r.world.pinpoint.injectLoss(1.0, true, false);
        boolean sawLost = false;
        int blocked = 0;
        for (int i = 0; i < 600; i++) {
            long before = g.route.bridge.pathsStarted();
            g.r.loop();
            RobotState s = g.r.robot.state();
            if (s.loc.pathBlocked) {
                blocked++;
                sawLost |= s.loc.pathBlockReason == RejectReason.PINPOINT_LOST;
                assertTrue("loop " + i + ": the block is a drive hold in AUTO", s.loc.driveHold);
                assertTrue("loop " + i + ": blocked is exactly 0 power", g.r.robot.outputs().drive.isZero());
                assertEquals("loop " + i + ": no path starts while blocked", before, g.route.bridge.pathsStarted());
                assertTrue(s.loc.pathBlockReason == RejectReason.PINPOINT_LOST
                        || s.loc.pathBlockReason == RejectReason.POSE_UNTRUSTED
                        || s.loc.pathBlockReason == RejectReason.ODOM_UNRELIABLE
                        || s.loc.pathBlockReason == RejectReason.HEADING_SUSPECT);
            }
            assertFalse("loop " + i + ": a Pinpoint loss never latches the hold", s.loc.holdLatched);
            if (!s.loc.pathBlocked && sawLost) {
                assertTrue("released only at LOCKED or COASTING", s.loc.trust.pathsAllowed());
                assertFalse("released only with the heading confirmed or not SUSPECT",
                        s.loc.headingSuspect && s.loc.pathBlockReason == RejectReason.HEADING_SUSPECT);
            }
        }
        assertTrue("the restart was seen as PINPOINT_LOST", sawLost);
        assertTrue("the block held the drive", blocked > 25);
    }
}
