package org.firstinspires.ftc.teamcode.sim.auto;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.RobotHooks;
import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.auto.exec.AutoRequestSource;
import org.firstinspires.ftc.teamcode.auto.exec.AutoWiring;
import org.firstinspires.ftc.teamcode.auto.plan.PlanField;
import org.firstinspires.ftc.teamcode.config.QbTuning;
import org.firstinspires.ftc.teamcode.config.TuningShadow;
import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.sim.MatchRunner;
import org.firstinspires.ftc.teamcode.sim.SimKineticPort;
import org.firstinspires.ftc.teamcode.sim.SimTiming;
import org.firstinspires.ftc.teamcode.sim.SimWorld;
import org.firstinspires.ftc.teamcode.world.RobotTracks;
import org.firstinspires.ftc.teamcode.world.TrackKind;
import org.firstinspires.ftc.teamcode.world.WorldModel;
import org.firstinspires.ftc.teamcode.world.WorldStep;
import org.firstinspires.ftc.teamcode.world.WorldWiring;
import org.junit.After;
import org.junit.Test;

/**
 * The competition AUTO on the whole robot loop with the production world model (AUTONOMY.md 8, finding on round 2):
 * the wall lasers' robot evidence on (the sim plant's laser gain and the sim's 0.6 m range, as a calibrated robot would
 * run it) and a partner standing beside the planned route on our half. Under G402 the only robot on our half in AUTO is
 * the partner: every beam-only track there must be the PARTNER (never an UNKNOWN the avoider pads as an opponent), the
 * lasers must actually see it, and the AUTO must still run its tasks. A second run with the shipped defaults (the
 * evidence off) adds no beam track at all.
 */
public class AutoWallEvidenceLoopTest {
    private final double[] gain = QbTuning.Loc.WALL_GAIN.clone();
    private final double range = QbTuning.World.WALL_ROBOT_RANGE_M;

    @After
    public void restore() {
        System.arraycopy(gain, 0, QbTuning.Loc.WALL_GAIN, 0, gain.length);
        QbTuning.World.WALL_ROBOT_RANGE_M = range;
        TuningShadow.bump();
    }

    /** A point and heading 1.5 m along the plan from its start (the same seed, an empty world). */
    private static double[] lanePoint() {
        SimKineticPort kinetic = new SimKineticPort();
        RobotHooks hooks = AutoWiring.hooks(null, kinetic, new RobotHooks().withTuning(new TuningShadow()),
                WorldStep.NONE);
        AutoRequestSource src = (AutoRequestSource) hooks.requests;
        MatchRunner r = runner(kinetic, hooks);
        r.phase(MatchInputs.Phase.RUNNING);
        RobotState s = r.robot.state();
        while (src.matchTimeS() < 30.0 && r.loopCount() < 20000) {
            r.loop();
            if (Math.hypot(s.xM - PlanField.START_X, s.yM - PlanField.START_Y) >= 1.5) {
                return new double[] {s.xM, s.yM, Math.atan2(s.vyMPerS, s.vxMPerS)};
            }
        }
        return null;
    }

    private static MatchRunner runner(SimKineticPort kinetic, RobotHooks hooks) {
        SimWorld.Options o = new SimWorld.Options().seed(3).start(PlanField.START_X, PlanField.START_Y,
                PlanField.START_H);
        MatchRunner r = new MatchRunner(o, SimTiming.Mode.CHARGED, kinetic, hooks);
        r.kind(MatchInputs.Kind.AUTO);
        r.loops(100);
        return r;
    }

    /** One AUTO with the production world model and a partner at {@code p}; returns {beam observations, bad loops}. */
    private static long[] run(double[] p, int[] tasks) {
        SimKineticPort kinetic = new SimKineticPort();
        TuningShadow view = new TuningShadow();
        WorldModel world = (WorldModel) WorldWiring.create(view);
        RobotHooks hooks = AutoWiring.hooks(null, kinetic, new RobotHooks().withTuning(view), world);
        AutoRequestSource src = (AutoRequestSource) hooks.requests;
        SimWorld.Options o = new SimWorld.Options().seed(3).start(PlanField.START_X, PlanField.START_Y,
                PlanField.START_H);
        MatchRunner r = new MatchRunner(o, SimTiming.Mode.CHARGED, kinetic, hooks);
        r.world.partnerRobot(p[0], p[1], p[2]);
        r.kind(MatchInputs.Kind.AUTO);
        r.loops(100);
        r.phase(MatchInputs.Phase.RUNNING);
        long bad = 0;
        double mid = FieldConfig.FIELD_SIZE_M / 2.0;
        while (src.matchTimeS() < 30.0 && r.loopCount() < 20000) {
            r.loop();
            RobotTracks t = world.robots();
            for (int i = 0; i < t.size(); i++) {
                if (t.beamOnly(i) && t.x(i) < mid && t.kind(i) != TrackKind.PARTNER) {
                    bad++;
                }
            }
        }
        tasks[0] = src.tasksStarted();
        System.out.println("AUTO with the world model, partner at (" + p[0] + ", " + p[1] + "): beam observations "
                + world.beams().observations() + ", beam tracks " + world.robots().beamTracks() + ", loops with a"
                + " non-partner beam track on our half " + bad + ", tasks " + tasks[0]);
        return new long[] {world.beams().observations(), bad};
    }

    @Test
    public void aPartnerBesideTheRouteIsThePartnerToTheWallBeams() {
        double[] lane = lanePoint();
        assertTrue("the plan drives 1.5 m off its start", lane != null);
        // beside the lane, square to the travel direction: robot half sides plus 16 cm
        double off = 2.0 * 9.0 * 0.0254 + 0.16;
        double px = lane[0] - off * StrictMath.sin(lane[2]);
        double py = lane[1] + off * StrictMath.cos(lane[2]);
        if (px > FieldConfig.FIELD_SIZE_M / 2.0 - 0.3 || px < 0.3 || py < 0.3 || py > FieldConfig.FIELD_SIZE_M - 0.3) {
            px = lane[0] + off * StrictMath.sin(lane[2]);
            py = lane[1] - off * StrictMath.cos(lane[2]);
        }
        double[] p = {px, py, lane[2]};
        assertTrue("the partner stands on our half", px < FieldConfig.FIELD_SIZE_M / 2.0);

        // a calibrated robot: the sim plant's laser scale, the evidence on at the sim's range
        for (int f = 1; f < QbTuning.Loc.WALL_GAIN.length; f++) {
            QbTuning.Loc.WALL_GAIN[f] = 1000.0;
        }
        QbTuning.World.WALL_ROBOT_RANGE_M = 0.6;
        TuningShadow.bump();
        int[] tasks = new int[1];
        long[] on = run(p, tasks);
        assertTrue("the wall lasers saw the partner: " + on[0], on[0] > 0);
        assertEquals("a beam-only track on our half in AUTO is the partner", 0, on[1]);
        assertTrue("the AUTO ran its tasks: " + tasks[0], tasks[0] >= 2);

        // the shipped defaults: the evidence is off
        restore();
        long[] off0 = run(p, tasks);
        assertEquals("no wall-beam evidence with the shipped defaults", 0, off0[0]);
    }
}
