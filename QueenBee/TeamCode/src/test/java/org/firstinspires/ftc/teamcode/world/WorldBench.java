package org.firstinspires.ftc.teamcode.world;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.config.TuningShadow;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.io.WebcamOutputs;
import org.firstinspires.ftc.teamcode.perception.CameraModel;
import org.firstinspires.ftc.teamcode.sim.SimWorld;
import org.firstinspires.ftc.teamcode.sim.perception.GeometricWebcam;

/**
 * An open-loop bench for the world model: a {@link SimWorld} with balls, seen by a {@link GeometricWebcam}, at a fixed
 * 20 ms loop. The robot pose is the sim chassis truth; there is no robot, superstructure, or localization.
 */
final class WorldBench {
    static final long PERIOD_NS = 20_000_000L;
    static final double LAP_X = 0.95;
    static final double LAP_Y = 1.7;
    static final double LAP_HALF_X = 0.55;
    static final double LAP_HALF_Y = 1.1;

    final SimWorld sim;
    final CameraModel camera;
    final GeometricWebcam cam;
    final WorldModel model;
    final Inputs in = new Inputs();
    final RobotState state = new RobotState();
    final LoopContext ctx = new LoopContext();
    final WebcamOutputs camOut = new WebcamOutputs();
    final TuningShadow tuning = new TuningShadow();
    long loop;
    /** The error of the pose the robot believes (m, m, rad). */
    double errX;
    double errY;
    double errH;

    WorldBench(Alliance alliance, long seed, double pitchDownDeg, GeometricWebcam.Options options,
               PartnerPreset preset) {
        sim = new SimWorld(new SimWorld.Options().seed(seed).balls(true).alliance(alliance));
        camera = CameraModel.fromConfigAtPitch(Math.toRadians(pitchDownDeg));
        cam = GeometricWebcam.on(sim, camera, options);
        model = new WorldModel(tuning, camera, preset);
        in.match.alliance = alliance;
        in.match.phase = MatchInputs.Phase.INIT;
        state.tuning = tuning;
        state.sup.countKnown = true;
    }

    WorldBench(long seed) {
        this(Alliance.RED, seed, 25.0, new GeometricWebcam.Options(), PartnerPreset.P0_UNKNOWN);
    }

    void place(double x, double y, double headingRad) {
        sim.chassis.place(x, y, headingRad);
    }

    void start(MatchInputs.Kind kind) {
        in.match.opModeKind = kind;
        in.match.phase = MatchInputs.Phase.RUNNING;
        in.match.started = true;
    }

    /** One 20 ms loop at the chassis pose as placed (it does not drive). */
    void step() {
        double x = sim.chassis.xM;
        double y = sim.chassis.yM;
        double h = sim.chassis.headingRad;
        long t = sim.nowNs() + PERIOD_NS;
        sim.advanceToNs(t);
        sim.chassis.place(x, y, h);
        stepAt(t);
    }

    /**
     * Moves the sim on one loop and places the robot at angle {@code ang} of a lap of the red half, heading along it;
     * returns the new sim time for {@link #stepAt}.
     */
    long lap(double ang) {
        long tNs = sim.nowNs() + PERIOD_NS;
        sim.advanceToNs(tNs);
        sim.chassis.place(LAP_X + LAP_HALF_X * Math.cos(ang), LAP_Y + LAP_HALF_Y * Math.sin(ang),
                Math.atan2(LAP_HALF_Y * Math.cos(ang), -LAP_HALF_X * Math.sin(ang)));
        return tNs;
    }

    /** One loop at sim time {@code tNs} (the sim already there, the chassis already placed). */
    void stepAt(long tNs) {
        state.xM = sim.chassis.xM + errX;
        state.yM = sim.chassis.yM + errY;
        state.headingRad = sim.chassis.headingRad + errH;
        state.omegaRadPerS = sim.chassis.omegaRadPerS;
        state.poseValid = true;
        state.matchPhase = in.match.phase;
        model.webcamRequest(in, state, camOut);
        cam.apply(camOut);
        cam.capture(sim, in.webcam);
        ctx.nowNs = tNs;
        ctx.dtS = loop == 0 ? 0.0 : PERIOD_NS * 1e-9;
        ctx.tS = tNs * 1e-9;
        ctx.loopIndex = loop++;
        model.update(in, state, ctx);
    }

    void run(double seconds) {
        int n = (int) Math.round(seconds * 1e9 / PERIOD_NS);
        for (int k = 0; k < n; k++) {
            step();
        }
    }
}
