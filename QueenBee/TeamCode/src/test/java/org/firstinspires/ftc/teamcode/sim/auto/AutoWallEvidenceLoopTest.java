package org.firstinspires.ftc.teamcode.sim.auto;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.config.QbTuning;
import org.firstinspires.ftc.teamcode.config.TuningShadow;
import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.sim.teleop.SimCalibration;
import org.firstinspires.ftc.teamcode.world.RobotTracks;
import org.firstinspires.ftc.teamcode.world.TrackKind;
import org.firstinspires.ftc.teamcode.world.WorldModel;
import org.firstinspires.ftc.teamcode.world.WorldWiring;
import org.junit.After;
import org.junit.Rule;
import org.junit.Test;
import org.junit.rules.ExternalResource;

/**
 * The AUTO with the production world model and a partner beside the planned route. Under G402 the only robot on our
 * half is the partner, so every track there from the wall lasers alone must be the PARTNER, never an UNKNOWN robot.
 */
public class AutoWallEvidenceLoopTest {
    /** An unmeasured shovel is never powered, and the AUTO then drives another route. */
    @Rule
    public final ExternalResource calibration = SimCalibration.rule();

    private final double[] gain = QbTuning.Loc.WALL_GAIN.clone();
    private final double range = QbTuning.World.WALL_ROBOT_RANGE_M;

    @After
    public void restore() {
        System.arraycopy(gain, 0, QbTuning.Loc.WALL_GAIN, 0, gain.length);
        QbTuning.World.WALL_ROBOT_RANGE_M = range;
        TuningShadow.bump();
    }

    /** One AUTO with the production world model and a partner at {@code p}; returns {beam observations, bad loops}. */
    private static long[] run(double[] p, int[] tasks) {
        TuningShadow view = new TuningShadow();
        WorldModel world = (WorldModel) WorldWiring.create(view);
        AutoRig a = new AutoRig(3, view, world);
        a.r.world.partnerRobot(p[0], p[1], p[2]);
        a.start(100);
        long bad = 0;
        double near = Double.POSITIVE_INFINITY;
        String nearAt = "";
        double mid = FieldConfig.FIELD_SIZE_M / 2.0;
        while (a.before(30.0)) {
            a.r.loop();
            RobotState s = a.r.robot.state();
            double d = Math.hypot(s.xM - p[0], s.yM - p[1]);
            if (d < near) {
                near = d;
                nearAt = "(" + s.xM + ", " + s.yM + ", " + s.headingRad + ")";
            }
            RobotTracks t = world.robots();
            for (int i = 0; i < t.size(); i++) {
                if (t.beamOnly(i) && t.x(i) < mid && t.kind(i) != TrackKind.PARTNER) {
                    bad++;
                }
            }
        }
        tasks[0] = a.src.tasksStarted();
        System.out.println("AUTO with the world model, partner at (" + p[0] + ", " + p[1] + "): beam observations "
                + world.beams().observations() + ", beam tracks " + world.robots().beamTracks() + ", loops with a"
                + " non-partner beam track on our half " + bad + ", tasks " + tasks[0]
                + ", closest " + near + " m at " + nearAt);
        return new long[] {world.beams().observations(), bad};
    }

    @Test
    public void aPartnerBesideTheRouteIsThePartnerToTheWallBeams() {
        double[] lane = AutoRig.lanePoint(3, 1.5);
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
