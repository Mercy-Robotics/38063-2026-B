package org.firstinspires.ftc.teamcode.world;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.nav.avoid.StaticKeepOuts;
import org.firstinspires.ftc.teamcode.nav.avoid.AvoidResult;
import org.firstinspires.ftc.teamcode.nav.avoid.RuleAvoider;
import org.firstinspires.ftc.teamcode.sim.perception.ScriptedArena;
import org.junit.Test;

/** A wall seen through a pose error is no robot, and a robot standing at the wall is one, whatever the pose error. */
public class WallRobotTest {
    private static final double[][] ERRORS = {{0.05, 0.0, 0.0}, {-0.05, 0.05, 0.0}, {0.10, 0.0, 0.0}, {-0.10, 0.0, 0.0},
            {0.0, -0.10, 0.0}, {0.0, 0.10, 0.0}, {-0.07, -0.07, 0.0}, {0.0, -0.05, Math.toRadians(1.5)},
            {0.0, -0.05, Math.toRadians(-1.5)}};

    private static WorldBench bench(double[] err, ScriptedArena arena) {
        WorldBench b = new WorldBench(7);
        b.sim.arena = arena;
        b.errX = err[0];
        b.errY = err[1];
        b.errH = err[2];
        b.start(MatchInputs.Kind.TELEOP);
        return b;
    }

    /** Loops with a published robot while the robot turns on the spot with no other robot on the field. */
    @Test
    public void wallsAreNoRobots() {
        int loops = 0;
        int phantom = 0;
        for (double[] err : ERRORS) {
            WorldBench b = bench(err, new ScriptedArena());
            for (int k = 0; k < 900; k++) {
                long t = b.sim.nowNs() + WorldBench.PERIOD_NS;
                b.sim.advanceToNs(t);
                b.sim.chassis.place(1.0, 1.0, k * 2.0 * Math.PI / 900.0);
                b.stepAt(t);
                loops++;
                WorldView v = b.model.view();
                if (v.robotCount() > 0) {
                    if (phantom++ % 60 == 0) {
                        System.out.println("phantom at (" + v.robotXM(0) + ", " + v.robotYM(0) + "), error " + err[0]
                                + ", " + err[1] + ", " + err[2]);
                    }
                }
            }
        }
        System.out.println("phantom robot loops " + phantom + " of " + loops);
        assertEquals(0, phantom);
    }

    /** Full speed along the wall at a robot parked there: the avoider stops us short, at every pose error. */
    @Test
    public void aRobotAtTheWallIsNeverDrivenInto() {
        double worst = Double.POSITIVE_INFINITY;
        for (double[] err : ERRORS) {
            ScriptedArena arena = new ScriptedArena();
            arena.add(true, false, 2.6, 0.27, 0.0, 0.0, 0, 0, 3.6, 3.6);
            WorldBench b = bench(err, arena);
            RuleAvoider avoider = new RuleAvoider();
            AvoidResult r = new AvoidResult();
            double x = 0.5;
            double y = 0.30;
            double vx = 0.0;
            double vy = 0.0;
            double dt = WorldBench.PERIOD_NS * 1e-9;
            double most = 6.0 * dt;
            b.place(x, y, 0.0);
            b.run(0.3);
            for (int k = 0; k < 250; k++) {
                b.state.vxMPerS = vx;
                b.state.vyMPerS = vy;
                avoider.filter(b.state, b.model.view(), b.ctx.tS, 1.8, 0.0, 0.0, r);
                vx += Math.max(-most, Math.min(most, r.vxMps - vx));
                vy += Math.max(-most, Math.min(most, r.vyMps - vy));
                x += vx * dt;
                y = Math.max(StaticKeepOuts.HALF_SIDE_M, y + vy * dt);
                long t = b.sim.nowNs() + WorldBench.PERIOD_NS;
                b.sim.advanceToNs(t);
                b.place(x, y, 0.0);
                b.stepAt(t);
                double gap = Math.max(Math.abs(2.6 - x), Math.abs(y - 0.27)) - 0.2286 - StaticKeepOuts.HALF_SIDE_M;
                worst = Math.min(worst, gap);
                assertTrue("error " + err[0] + ", " + err[1] + ", " + err[2] + ": hit at x " + x + " y " + y, gap > 0.0);
            }
            assertTrue("it drove", x > 1.0);
        }
        System.out.println("closest gap to the robot at the wall " + worst + " m");
    }

    /** An 18 in robot touching the audience wall, 1.3 m ahead along it. */
    @Test
    public void aRobotAtTheWallIsARobot() {
        for (double[] err : ERRORS) {
            ScriptedArena arena = new ScriptedArena();
            arena.add(true, false, 2.0, 0.27, 0.0, 0.0, 0, 0, 3.6, 3.6);
            WorldBench b = bench(err, arena);
            b.place(0.7, 0.45, 0.0);
            b.run(1.0);
            WorldView v = b.model.view();
            String at = "error " + err[0] + ", " + err[1] + ", " + err[2];
            assertEquals(at, 1, v.robotCount());
            double d = Math.hypot(v.robotXM(0) - 2.0 - err[0], v.robotYM(0) - 0.27 - err[1]);
            System.out.println(at + ": track (" + v.robotXM(0) + ", " + v.robotYM(0) + ") off by " + d);
            assertTrue(at + ": off by " + d, d < 0.30);
            assertTrue(at, v.robotConf(0) >= RobotTracks.CONF_PUBLISH);
        }
    }
}
