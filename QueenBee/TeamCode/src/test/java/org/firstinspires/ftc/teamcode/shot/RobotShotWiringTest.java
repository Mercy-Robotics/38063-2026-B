package org.firstinspires.ftc.teamcode.shot;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotSame;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.RobotHooks;
import org.firstinspires.ftc.teamcode.config.QbTuning;
import org.firstinspires.ftc.teamcode.config.TuningShadow;
import org.firstinspires.ftc.teamcode.config.TuningSnapshot;
import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.core.Alerts;
import org.firstinspires.ftc.teamcode.core.ComputeWorker;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.game.HiveModel;
import org.firstinspires.ftc.teamcode.game.TagMap;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.io.Outputs;
import org.firstinspires.ftc.teamcode.localization.PoseState;
import org.firstinspires.ftc.teamcode.localization.Trust;
import org.firstinspires.ftc.teamcode.localization.TagUpdate;
import org.firstinspires.ftc.teamcode.logging.InputRecorder;
import org.firstinspires.ftc.teamcode.math.Vec3;
import org.firstinspires.ftc.teamcode.sim.MatchRunner;
import org.firstinspires.ftc.teamcode.sim.SimShotSurfaces;
import org.firstinspires.ftc.teamcode.sim.SimKineticPort;
import org.firstinspires.ftc.teamcode.sim.SimTiming;
import org.firstinspires.ftc.teamcode.sim.SimWorld;
import org.junit.Test;

/**
 * M4-PLAN.md 7 step 1 ({@code RobotShotWiringTest}): {@code Robot} step 8 runs {@link ShotStep} after localization on
 * the sim robot. It builds the shot inputs once per loop, writes {@code RobotState.shot} and {@code RobotState.fire}
 * every loop and hands both to the recorder, never writes a gate command (G4), refuses field aim on an untrusted pose
 * with the {@code POSE_UNTRUSTED} sub-reason for each cause, and not on a trusted one (G23), sets the localizer's goal cell
 * from the armed target (G22), binds the tuning view's values to the HIVE target (G14), predicts run B's wheel speed at
 * release from the observer, and shows the surface state on the INIT screen. The camera-relative half of G23 waits for
 * localization to fill the camera fields of {@code ShotInputs} (docs/m4/M4-REPORT.md, review fixes).
 */
public class RobotShotWiringTest {
    /** Loops recorded and the last records seen by the recorder. */
    static final class Recorder implements InputRecorder {
        int shots;
        int outputs;
        boolean lastFeasible;

        @Override
        public void recordInputs(LoopContext ctx, Inputs in) {
        }

        @Override
        public void recordOutputs(LoopContext ctx, Outputs out) {
            outputs++;
        }

        @Override
        public void recordShot(ShotSolution solution, FireReasons fire) {
            shots++;
            lastFeasible = solution.feasible;
        }
    }

    /** The sim robot still, 1.1 m in front of the red up CELL, the HIVE state known, TeleOp RUNNING. */
    private static MatchRunner inFront(Recorder rec) {
        double x = FieldConfig.HIVE_RED_CENTER_X_M;
        double y = 0.5 * FieldConfig.FIELD_SIZE_M - FieldConfig.HIVE_AIM_OUT_M - 1.1;
        MatchRunner r = new MatchRunner(new SimWorld.Options().seed(21).start(x, y, 0.5 * Math.PI),
                SimTiming.Mode.IDEAL, new SimKineticPort(), new RobotHooks().withRecorder(rec));
        r.robot.localization().hives().assume(TagMap.HIVE_RED, true);
        r.kind(MatchInputs.Kind.TELEOP);
        return r;
    }

    @Test
    public void stepEightSolvesAndGatesEveryLoopWithoutAGateCommand() {
        Recorder rec = new Recorder();
        MatchRunner r = inFront(rec);
        r.loops(20);
        r.phase(MatchInputs.Phase.RUNNING);
        r.loops(60);
        ShotStep shot = r.robot.shotStep();
        ShotInputs in = shot.inputs();
        assertTrue("the target is armed", in.target.valid);
        assertEquals(ShotTarget.KIND_HIVE_CELL, in.target.kind);
        assertEquals("every loop recorded its shot records", rec.outputs, rec.shots);
        assertEquals(80, rec.shots);
        // the state carries this loop's answer and the gate's record (the same objects the recorder was handed)
        assertEquals(FireMode.AUTO_SCORE.ordinal(), r.robot.state().fire.modeCode);
        assertEquals(rec.lastFeasible, r.robot.state().shot.feasible);
        // compute-only (G4): the gate is shut, and the committed C0 stage refuses auto-fire
        assertFalse(r.robot.state().fire.permit);
        assertTrue(r.robot.state().fire.isBlocked(FireReason.UNCALIBRATED));
        assertEquals(0.0, r.robot.outputs().indexer.gatePower, 0.0);
        // the M5 sources fail closed
        assertFalse(in.liftKnown);
        assertFalse(in.turretZeroValid);
        assertFalse(in.ballStaged);
    }

    @Test
    public void theGoalCellFollowsTheArmedTarget() {
        MatchRunner r = inFront(new Recorder());
        r.loops(20);
        r.phase(MatchInputs.Phase.RUNNING);
        r.loops(5);
        ShotStep shot = r.robot.shotStep();
        assertEquals(TagMap.HIVE_RED, shot.goalHive());
        assertEquals(shot.inputs().target.id, HiveModel.cellTargetId(shot.goalHive(), shot.goalCell()));
        // the localizer itself holds the goal (G22), not only the shot step
        TagUpdate tags = r.robot.localization().localizer().tagUpdate();
        assertEquals(shot.goalHive(), tags.goalHive());
        assertEquals(shot.goalCell(), tags.goalCell());
    }

    @Test
    public void noTargetWithoutTheHiveStateAndNoGoalCell() {
        MatchRunner r = new MatchRunner(new SimWorld.Options().seed(22), SimTiming.Mode.IDEAL, new SimKineticPort(),
                new RobotHooks());
        r.kind(MatchInputs.Kind.TELEOP);
        r.loops(20);
        r.phase(MatchInputs.Phase.RUNNING);
        r.loops(5);
        ShotStep shot = r.robot.shotStep();
        // the precondition, stated (the target arms at ASSUMED, so UNKNOWN is the case under test)
        assertEquals(HiveModel.UNKNOWN, r.robot.localization().hives().confidence(TagMap.HIVE_RED), 0.0);
        assertFalse("no target while the HIVE state is unknown", shot.inputs().target.valid);
        assertEquals(-1, shot.inputs().hiveTiltCode);
        assertEquals(-1, shot.goalHive());
        assertEquals(-1, shot.goalCell());
        assertEquals(-1, r.robot.localization().localizer().tagUpdate().goalHive());
        assertFalse(r.robot.state().shot.feasible);
    }

    @Test
    public void theTargetFollowsTheTuningView() {
        TuningSnapshot saved = TuningSnapshot.take();
        try {
            MatchRunner r = inFront(new Recorder());
            r.loops(5);
            ShotInputs in = r.robot.shotStep().inputs();
            assertTrue(in.target.valid);
            assertTrue("the tilt code is logged at ASSUMED too", in.hiveTiltCode >= 0);
            Vec3 aim0 = new Vec3();
            aim0.set(in.target.aim.x, in.target.aim.y, in.target.aim.z);
            double nx = in.target.normal.x;
            double ny = in.target.normal.y;
            double nz = in.target.normal.z;
            QbTuning.Shot.AIM_BIAS_LONG_M += 0.02; // a Kinetic edit in INIT
            TuningShadow.bump();
            r.loops(1);
            // the aim moved 20 mm further along -n on the loop the edit landed
            assertEquals(aim0.x - 0.02 * nx, in.target.aim.x, 1e-9);
            assertEquals(aim0.y - 0.02 * ny, in.target.aim.y, 1e-9);
            assertEquals(aim0.z - 0.02 * nz, in.target.aim.z, 1e-9);
        } finally {
            saved.restore();
            TuningShadow.bump();
        }
    }

    /** A shot step on the committed surfaces, the red up CELL armed, a pose 1.1 m in front of it with a fresh fix. */
    private static final class Bench {
        final ShotParams p = ShotParams.defaults();
        final ShotStep step = new ShotStep(p, null, new Alerts(), null, false, null, SimShotSurfaces.COMMITTED);
        final Inputs io = new Inputs();
        final PoseState pose = new PoseState();
        final HiveModel hives = new HiveModel();
        final LoopContext ctx = new LoopContext();
        final ShotSolution sol = new ShotSolution();
        final FireReasons fire = new FireReasons();

        Bench() {
            io.match.phase = MatchInputs.Phase.RUNNING;
            io.match.opModeKind = MatchInputs.Kind.TELEOP;
            pose.xM = FieldConfig.HIVE_RED_CENTER_X_M;
            pose.yM = 0.5 * FieldConfig.FIELD_SIZE_M - FieldConfig.HIVE_AIM_OUT_M - 1.1;
            pose.headingRad = 0.5 * Math.PI;
            pose.fixAgeS = 0.1; // a fresh fix: NO_RECENT_FIX can only be the trust term
            pose.trust = Trust.LOCKED;
            hives.assume(TagMap.HIVE_RED, true);
        }

        void update(boolean poseTrusted, boolean pinpointLost) {
            ctx.nowNs += 20_000_000L;
            ctx.tS += 0.02;
            step.update(io, pose, true, poseTrusted, pinpointLost, hives, ctx, false, 0.0, sol, fire);
        }
    }

    @Test
    public void anUntrustedPoseRefusesFieldAimAndATrustedOneDoesNot() {
        Bench b = new Bench();
        // the control: trusted pose, fresh fix, the target armed, field aim
        b.update(true, false);
        assertTrue(b.step.inputs().target.valid);
        assertTrue(b.step.inputs().poseTrusted);
        assertFalse(b.fire.isBlocked(FireReason.NO_RECENT_FIX));
        assertFalse(b.step.solver().usedCameraAim);
        // each untrusted cause refuses field aim with POSE_UNTRUSTED (no camera aim on the robot yet)
        b.update(false, false); // the localizer's trust
        assertUntrusted(b, "poseTrusted false");
        b.pose.headingSuspect = true; // heading SUSPECT
        b.update(true, false);
        assertUntrusted(b, "heading SUSPECT");
        assertTrue(b.step.inputs().headingSuspect);
        b.pose.headingSuspect = false;
        b.pose.driveHold = true; // the HEADING_DISAGREE hold
        b.update(true, false);
        assertUntrusted(b, "HEADING_DISAGREE hold");
        b.pose.driveHold = false;
        b.update(true, true); // a lost Pinpoint: also its velocity is not trusted
        assertUntrusted(b, "Pinpoint lost");
        assertFalse(b.step.inputs().velocityValid);
        b.pose.trust = Trust.LOST; // a trust state paths may not run on
        b.update(true, false);
        assertUntrusted(b, "trust LOST");
        // back to trusted: the refusal goes
        b.pose.trust = Trust.LOCKED;
        b.update(true, false);
        assertFalse(b.fire.isBlocked(FireReason.NO_RECENT_FIX));
    }

    private static void assertUntrusted(Bench b, String what) {
        assertFalse(what, b.step.inputs().poseTrusted);
        assertTrue(what, b.fire.isBlocked(FireReason.NO_RECENT_FIX));
        assertEquals(what, FireReasons.SUB_POSE_UNTRUSTED, b.fire.subOf(FireReason.NO_RECENT_FIX));
        assertFalse(what, b.fire.permit);
    }

    @Test
    public void runBFliesTheObserversPredictedWheelSpeedAndAStaleReadAges() {
        Bench b = new Bench();
        b.io.shooter.connected = true;
        long counts = 0;
        double omega = 100.0; // main shaft, spinning up under 12 V
        for (int i = 0; i < 25; i++) {
            omega += 8.0;
            counts += Math.round(omega * 0.02 / (2.0 * Math.PI) * WheelSpeedObserver.COUNTS_PER_REV);
            b.io.shooter.wheelCounts = counts;
            b.io.shooter.wheelCountsPerS = omega / (2.0 * Math.PI) * WheelSpeedObserver.COUNTS_PER_REV;
            b.io.shooter.sampleNs = b.ctx.nowNs + 20_000_000L - 2_000_000L; // read 2 ms before the loop time
            b.ctx.nowNs += 20_000_000L;
            b.ctx.tS += 0.02;
            b.step.update(b.io, b.pose, true, true, false, b.hives, b.ctx, false, 12.0, b.sol, b.fire);
        }
        ShotInputs in = b.step.inputs();
        assertTrue(in.wheelValid);
        assertEquals("the age is the sample's, not zero", 0.002, in.wheelAgeS, 1e-9);
        double tau = Math.max(b.step.solver().tau(in, ShotParams.POLLEN), b.step.solver().tau(in, ShotParams.NECTAR));
        assertEquals(b.step.observer().predictAtRelease(12.0, tau + in.wheelAgeS), in.wheelAtReleaseRadPerS, 1e-9);
        assertTrue("spinning up: the ball meets a faster wheel", in.wheelAtReleaseRadPerS > in.wheelRadPerS);
        // the same bulk-read stamp again: not a new sample, so the wheel ages and the gate refuses it as stale
        for (int i = 0; i < 3; i++) {
            b.ctx.nowNs += 20_000_000L;
            b.ctx.tS += 0.02;
            b.step.update(b.io, b.pose, true, true, false, b.hives, b.ctx, false, 12.0, b.sol, b.fire);
        }
        assertTrue(in.wheelAgeS > FireGate.MECH_MAX_AGE_S);
        assertTrue(b.fire.isBlocked(FireReason.WHEEL_NOT_AT_SPEED));
        assertEquals(FireReasons.SUB_STALE, b.fire.subOf(FireReason.WHEEL_NOT_AT_SPEED));
    }

    @Test
    public void theInitScreenShowsTheSurfaceState() {
        MatchRunner r = inFront(new Recorder());
        r.loops(5);
        StringBuilder sb = new StringBuilder();
        r.robot.initLines(sb);
        assertTrue(sb.toString(), sb.toString().contains("Shot surface: OK"));
        assertSame(ShotStep.SurfaceState.OK, r.robot.shotStep().surfaceState());

        ShotStep none = new ShotStep(ShotParams.defaults(), null, new Alerts(), ComputeWorker.inline(() -> 0L), false,
                null, ShotSurfaceSource.NONE);
        StringBuilder sb2 = new StringBuilder();
        none.initLine(sb2);
        assertTrue(sb2.toString(), sb2.toString().contains("not loaded (MANUAL preset only)"));

        Alerts alerts = new Alerts();
        ShotStep failed = new ShotStep(ShotParams.defaults(), null, alerts, ComputeWorker.inline(() -> 0L), false, null,
                ShotSurfaceSource.fromStreams(name -> {
                    throw new java.io.FileNotFoundException(name);
                }));
        assertSame(ShotStep.SurfaceState.FAILED, failed.surfaceState());
        assertNotSame(ShotStep.SurfaceState.OK, failed.surfaceState());
    }
}
