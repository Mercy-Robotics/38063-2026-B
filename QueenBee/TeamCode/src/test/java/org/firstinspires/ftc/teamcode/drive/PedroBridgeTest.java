package org.firstinspires.ftc.teamcode.drive;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.pedropathing.algorithm.ForesightConfig;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.io.DriveOutputs;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.io.OdometryInputs;
import org.firstinspires.ftc.teamcode.sim.SimKineticPort;
import org.firstinspires.ftc.teamcode.sim.PedroRig;
import org.firstinspires.ftc.teamcode.sim.SimFiles;
import org.junit.Test;

import java.io.File;
import java.util.ArrayList;
import java.util.List;

/**
 * {@link PedroBridge} (M1-PLAN.md 5.2, TEST-PLAN.md 4.11, AUTO-SPIN.md 8): the start refusals, the Pedro exception
 * (rethrown once for {@code PhaseGuard}, then {@link SticksDrive}), the Kinetic adapter at 10 Hz and never in competition
 * mode, the NaN guard, BRAKE through a path, the untrusted-pose hold and stop, the logged dt, and the single follower
 * owner. Driven with hand-filled inputs (no sim world).
 */
public class PedroBridgeTest {
    private final Inputs in = new Inputs();
    private final RobotState state = new RobotState();
    private final LoopContext ctx = new LoopContext();
    private final DriveOutputs out = new DriveOutputs();

    private void ready() {
        in.odometry.connected = true;
        in.odometry.status = OdometryInputs.Status.READY;
        state.matchPhase = MatchInputs.Phase.RUNNING;
        state.poseValid = true;
        state.poseTrusted = true;
        state.poseSeededThisLoop = false;
        state.xM = 1.0;
        state.yM = 1.0;
        state.headingRad = 0.0;
    }

    private void loop(PedroBridge b, int i) {
        ctx.loopIndex = i;
        ctx.tS = i * 0.02;
        ctx.dtS = i == 0 ? 0.0 : 0.02;
        ctx.dtCappedS = ctx.dtS;
        out.zero();
        b.step(in, state, ctx, out);
    }

    private void requestLeg(PedroBridge b) {
        b.follow(PedroRig.line(1.0, 1.0, 0.0, 2.0, 1.0, 0.0), 2.0, 1.0, 0.0, 5.0);
    }

    @Test
    public void refusesUntilRunningReadySeededAndPastTheSeedLoop() {
        PedroBridge b = new PedroBridge(new SimKineticPort());
        ready();
        requestLeg(b);

        state.matchPhase = MatchInputs.Phase.INIT;
        loop(b, 0);
        assertEquals(PedroBridge.Refusal.NOT_RUNNING, b.refusal());

        state.matchPhase = MatchInputs.Phase.RUNNING;
        in.odometry.status = OdometryInputs.Status.CALIBRATING;
        loop(b, 1);
        assertEquals(PedroBridge.Refusal.NOT_READY, b.refusal());

        in.odometry.status = OdometryInputs.Status.READY;
        in.odometry.connected = false;
        loop(b, 2);
        assertEquals("a disconnected Pinpoint is not READY", PedroBridge.Refusal.NOT_READY, b.refusal());

        in.odometry.connected = true;
        state.poseValid = false;
        loop(b, 3);
        assertEquals(PedroBridge.Refusal.POSE_NOT_SEEDED, b.refusal());

        state.poseValid = true;
        state.poseSeededThisLoop = true;
        loop(b, 4);
        assertEquals(PedroBridge.Refusal.SEED_LOOP, b.refusal());
        assertTrue("still waiting", b.pending());
        assertEquals("no path started", 0, b.pathsStarted());
        assertTrue("zero power while refused", out.isZero());

        state.poseSeededThisLoop = false;
        loop(b, 5);
        assertEquals(PedroBridge.Refusal.NONE, b.refusal());
        assertEquals(1, b.pathsStarted());
        assertTrue(b.active());
        assertEquals(DriveOutputs.Source.PEDRO, out.source);
        assertFalse("Pedro drives forward", out.isZero());
    }

    @Test
    public void aPedroExceptionSwitchesToSticksForTheRestOfTheOpMode() {
        ForesightConfig throwing = new ForesightConfig(c -> {
            PedroBridge.applyTuning(c);
            c.headingFeedback.set((target, error) -> {
                throw new IllegalStateException("test throw");
            });
        });
        PedroBridge b = new PedroBridge(new SimKineticPort(), throwing);
        ready();
        in.gamepad.connected[0] = true;
        in.gamepad.leftY[0] = -0.5;                      // stick forward
        requestLeg(b);
        try {
            loop(b, 1);
            org.junit.Assert.fail("the Pedro exception is rethrown once, so PhaseGuard raises PHASE_DRIVE");
        } catch (IllegalStateException e) {
            assertTrue(e.getMessage(), e.getMessage().contains("test throw"));
        }
        assertTrue("failed", b.failed());
        assertTrue(b.failure(), b.failure().contains("test throw"));
        assertEquals(PedroBridge.Refusal.FAILED, b.refusal());
        requestLeg(b);
        loop(b, 2);
        assertEquals("sticks after (not rethrown again)", DriveOutputs.Source.STICKS, out.source);
        assertEquals(0.5, out.power(DriveOutputs.FL), 1e-12);
        assertEquals("no second path", 1, b.pathsStarted());
        in.match.opModeKind = MatchInputs.Kind.AUTO;
        loop(b, 3);
        assertTrue("in AUTO the sticks fallback holds zero power", out.isZero());
        assertTrue(out.brake);
    }

    @Test
    public void brakeStaysOnThroughAPathAndItsStop() {
        PedroBridge b = new PedroBridge(new SimKineticPort());
        ready();
        requestLeg(b);
        for (int i = 1; i < 20; i++) {
            loop(b, i);
            assertTrue("BRAKE while Pedro drives (its FLOAT request is not mirrored), loop " + i, out.brake);
        }
        assertFalse(out.isZero());
        b.stop();
        loop(b, 20);
        assertTrue(out.isZero());
        assertTrue("BRAKE after the stop", out.brake);
    }

    @Test
    public void anUntrustedPoseHoldsZeroThenStopsThePath() {
        PedroBridge b = new PedroBridge(new SimKineticPort());
        ready();
        requestLeg(b);
        loop(b, 1);
        assertTrue(b.active());
        assertFalse(out.isZero());
        int i = 2;
        for (int k = 0; k < PedroBridge.UNTRUSTED_STOP_LOOPS - 1; k++) {
            state.poseTrusted = false;                   // a refused reading: the pose is held
            loop(b, i++);
            assertTrue("zero power on a held pose", out.isZero());
            assertTrue(out.brake);
            assertEquals("the hold is logged", DriveOutputs.Source.POSE_HOLD, out.source);
            assertTrue("the path waits", b.active());
        }
        state.poseTrusted = true;
        loop(b, i++);
        assertEquals("resumes on a trusted loop", DriveOutputs.Source.PEDRO, out.source);
        assertFalse(out.isZero());
        for (int k = 0; k < PedroBridge.UNTRUSTED_STOP_LOOPS; k++) {
            state.poseTrusted = false;
            loop(b, i++);
        }
        assertFalse("stopped after 5 untrusted loops in a row", b.active());
        assertEquals(LegEnd.State.ABORTED, b.legState());
        assertEquals(1, b.poseStops());
        assertEquals(2 * PedroBridge.UNTRUSTED_STOP_LOOPS - 1, b.poseHoldLoops());
        state.poseTrusted = true;
        loop(b, i);
        assertTrue(out.isZero());
        assertEquals(DriveOutputs.Source.NONE, out.source);
    }

    @Test
    public void aNanFromPedroIsWrittenAsZeroAndLatchesDriveNan() {
        ForesightConfig nan = new ForesightConfig(c -> {
            PedroBridge.applyTuning(c);
            c.forwardTranslational.set((target, error) -> Double.NaN);
            c.strafeTranslational.set((target, error) -> Double.NaN);
            c.headingFeedback.set((target, error) -> Double.NaN);
            c.coast.set((target, error) -> Double.NaN);
            c.brake.set((target, error) -> Double.NaN);
        });
        PedroBridge b = new PedroBridge(new SimKineticPort(), nan);
        ready();
        requestLeg(b);
        loop(b, 1);
        loop(b, 2);
        assertFalse("no exception", b.failed());
        assertTrue("Pedro produced a NaN", b.pedroNanCount() > 0);
        assertTrue("all four written as 0", out.isZero());
        assertTrue("DRIVE_NAN latched", out.nanLatched());
        assertEquals(DriveOutputs.Source.PEDRO, out.nanSource());
    }

    @Test
    public void kineticAdapterRunsAt10HzAndNeverInCompetitionMode() {
        SimKineticPort k = new SimKineticPort();
        PedroBridge b = new PedroBridge(k);
        ready();
        requestLeg(b);
        for (int i = 0; i < 100; i++) {                  // 2 s of 20 ms loops
            loop(b, i);
        }
        assertEquals("10 Hz on the loop clock", 20, k.pedroAdapterCalls);
        assertEquals(20, b.adapterCalls());

        SimKineticPort comp = new SimKineticPort();
        comp.competitionMode(true);
        PedroBridge c = new PedroBridge(comp);
        requestLeg(c);
        for (int i = 0; i < 100; i++) {
            loop(c, i);
        }
        assertEquals("never in competition mode", 0, comp.pedroAdapterCalls);
    }

    @Test
    public void idleBridgeSendsZeroWithBrake() {
        PedroBridge b = new PedroBridge(new SimKineticPort());
        ready();
        loop(b, 1);
        assertTrue(out.isZero());
        assertTrue(out.brake);
        assertFalse(b.active());
    }

    @Test
    public void stopDropsTheRequestAndTheLeg() {
        PedroBridge b = new PedroBridge(new SimKineticPort());
        ready();
        requestLeg(b);
        loop(b, 1);
        assertTrue(b.active());
        b.stop();
        loop(b, 2);
        assertFalse(b.active());
        assertTrue(out.isZero());
        assertEquals(LegEnd.State.IDLE, b.legState());
    }

    /** One follower owner; {@code update(dt)} with the logged dt only; no Pedro import elsewhere in drive. */
    @Test
    public void singleOwnerAndLoggedDtBySourceScan() {
        List<String> bad = new ArrayList<>();
        for (File f : SimFiles.javaFiles(SimFiles.teamMainDir())) {
            String rel = f.getPath().replace('\\', '/');
            if (rel.contains("/com/kinetic/")) {
                continue;
            }
            String code = SimFiles.code(SimFiles.read(f));
            boolean bridge = rel.endsWith("drive/PedroBridge.java");
            if (!bridge && (code.contains("new Follower(") || code.contains("newFollower("))) {
                bad.add(f.getName() + " builds a Pedro follower");
            }
            if (!bridge && code.contains("PinpointLocalizer")) {
                bad.add(f.getName() + " names Pedro's PinpointLocalizer (AUTO-SPIN C1)");
            }
            if (bridge) {
                if (code.matches("(?s).*follower\\.update\\(\\s*\\).*")) {
                    bad.add("PedroBridge calls follower.update() (wall clock)");
                }
                if (!code.contains("follower.update(ctx.dtS)")) {
                    bad.add("PedroBridge must call follower.update(ctx.dtS)");
                }
            }
        }
        assertEquals(new ArrayList<String>(), bad);
    }
}
