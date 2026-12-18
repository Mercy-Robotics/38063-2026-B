package org.firstinspires.ftc.teamcode.world;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.config.TuningShadow;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.io.WebcamOutputs;
import org.firstinspires.ftc.teamcode.perception.PixelRules;
import org.firstinspires.ftc.teamcode.sim.ball.FieldBalls;
import org.firstinspires.ftc.teamcode.sim.perception.GeometricWebcam;
import org.firstinspires.ftc.teamcode.sim.perception.ScriptedArena;
import org.firstinspires.ftc.teamcode.io.WebcamInputs;

/**
 * A recorded busy stretch for the world's budget and allocation tests: a robot lapping the red half with 14 loose balls,
 * the GARDEN, two other robots, the sim webcam's errors, and a FLOWER in view now and then, taped as the world's inputs
 * per loop (frame, pose, S2 counts). {@link #play} feeds a fresh {@link WorldModel} from the tape, looping it with the
 * clock and the frame stamps moved on, so the measured work is the world alone (no sim, no webcam model).
 */
final class WorldTape {
    final int loops;
    private final WebcamInputs[] frames;
    private final double[] pose;
    private final int[] held;
    private final int[] launched;
    private final long periodNs = WorldBench.PERIOD_NS;

    final WorldModel model;
    final Inputs in = new Inputs();
    final RobotState state = new RobotState();
    final LoopContext ctx = new LoopContext();
    final WebcamOutputs camOut = new WebcamOutputs();
    private long played;
    private long lastKey;

    WorldTape(int loops, long seed) {
        this.loops = loops;
        frames = new WebcamInputs[loops];
        pose = new double[3 * loops];
        held = new int[loops];
        launched = new int[loops];
        WorldBench b = new WorldBench(Alliance.RED, seed, 25.0, new GeometricWebcam.Options(), PartnerPreset.P0_UNKNOWN);
        FieldBalls.garden(b.sim.balls(), Alliance.RED);
        FieldBalls.looseAfterAuto(b.sim.balls(), seed + 1, 14);
        ScriptedArena arena = new ScriptedArena();
        arena.add(true, true, 0.9, 2.6, 0.3, 0.0, 0.5, 2.6, 1.6, 2.6);
        arena.add(false, false, 2.0, 1.0, 0.0, 0.4, 2.0, 0.6, 2.0, 2.8);
        b.sim.arena = arena;
        b.start(MatchInputs.Kind.TELEOP);
        double t = 0.0;
        for (int k = 0; k < loops; k++) {
            double ang = 0.6 * t;
            double x = 0.95 + 0.55 * Math.cos(ang);
            double y = 1.7 + 1.1 * Math.sin(ang);
            double h = Math.atan2(1.1 * Math.cos(ang), -0.55 * Math.sin(ang));
            long tNs = b.sim.nowNs() + periodNs;
            b.sim.advanceToNs(tNs);
            b.sim.chassis.place(x, y, h);
            b.state.sup.heldCount = (k / 400) % 4;
            b.state.sup.launchCount = k / 900;
            b.stepAt(tNs);
            frames[k] = new WebcamInputs();
            PixelRules.copyFrame(b.in.webcam, frames[k]);
            pose[3 * k] = x;
            pose[3 * k + 1] = y;
            pose[3 * k + 2] = h;
            held[k] = b.state.sup.heldCount;
            launched[k] = b.state.sup.launchCount;
            t += 0.02;
        }
        model = new WorldModel(new TuningShadow(), b.camera, PartnerPreset.P0_UNKNOWN);
        state.tuning = new TuningShadow();
        state.sup.countKnown = true;
        in.match.alliance = Alliance.RED;
        in.match.opModeKind = MatchInputs.Kind.TELEOP;
        in.match.phase = MatchInputs.Phase.RUNNING;
    }

    /** Sets up loop {@code played} (inputs and state); not timed. */
    void prepare() {
        int k = (int) (played % loops);
        long lap = played / loops;
        long offset = lap * loops * periodNs;
        WebcamInputs f = frames[k];
        PixelRules.copyFrame(f, in.webcam);
        in.webcam.captureNs = f.captureNs + offset;
        in.webcam.frameKey = f.frameKey + lap * 1_000_000L;
        lastKey = in.webcam.frameKey;
        state.xM = pose[3 * k];
        state.yM = pose[3 * k + 1];
        state.headingRad = pose[3 * k + 2];
        state.omegaRadPerS = 0.0;
        state.poseValid = true;
        state.sup.heldCount = held[k] + (int) (4 * lap);
        state.sup.launchCount = launched[k] + (int) (4 * lap);
        ctx.nowNs = (played + 1) * periodNs;
        ctx.tS = ctx.nowNs * 1e-9;
        ctx.dtS = 0.02;
        ctx.loopIndex = played;
        played++;
    }

    /** The timed part: the world step and the webcam request. */
    void run() {
        model.update(in, state, ctx);
        model.webcamRequest(in, state, camOut);
    }

    void play(int n) {
        for (int i = 0; i < n; i++) {
            prepare();
            run();
        }
    }

    long lastKey() {
        return lastKey;
    }
}
