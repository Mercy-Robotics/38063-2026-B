package org.firstinspires.ftc.teamcode.sim.autonomy;

import java.util.ArrayList;
import java.util.List;

import org.firstinspires.ftc.teamcode.sim.SimWorld;
import org.firstinspires.ftc.teamcode.sim.world.AgentPolicy;
import org.firstinspires.ftc.teamcode.sim.world.SimAgent;
import org.firstinspires.ftc.teamcode.sim.world.SimArena;

/**
 * Other robots for the autonomy sims until lane D's arena lands (AUTONOMY.md 12.2: "until then use static boxes"):
 * agents that move kinematically by their {@link AgentPolicy} (a parked partner, a defender that patrols a line) and
 * never push anything: a box whose next step would bring it closer and within {@link #BLOCK_GAP_M} of our footprint
 * waits instead (a patrol turns back after {@link #BLOCK_TURN_S}). Contact is judged by {@link ContactJudge}, not
 * modeled (our robot is never pushed by a box). Plugs into {@code SimWorld.arena}.
 */
public final class StaticBoxes implements SimArena {
    private final List<SimAgent> agents = new ArrayList<>();
    private final double[] cmd = new double[3];
    /** A box stops this short of our footprint (m): a defender that shadows but does not ram (lane D adds pushing). */
    static final double BLOCK_GAP_M = 0.15;
    /** A patrolling box blocked this long turns back (a defender that gives up the lane rather than wait for good). */
    static final double BLOCK_TURN_S = 1.5;
    private final List<double[]> blockedSince = new ArrayList<>();

    public SimAgent add(boolean red, boolean partner, double x, double y, double heading, AgentPolicy policy) {
        SimAgent a = new SimAgent(agents.size(), red, partner, x, y, heading);
        a.policy = policy == null ? AgentPolicy.STATIONARY : policy;
        agents.add(a);
        blockedSince.add(new double[] {Double.NaN});
        return a;
    }

    @Override
    public void step(SimWorld world, double h, long tNs) {
        double tS = tNs * 1e-9;
        org.firstinspires.ftc.teamcode.sim.ball.RobotTruth us = world.balls().robot();
        for (int i = 0; i < agents.size(); i++) {
            SimAgent a = agents.get(i);
            double[] since = blockedSince.get(i);
            a.policy.command(a, world, tS, cmd);
            double nx = a.xM + cmd[0] * h;
            double ny = a.yM + cmd[1] * h;
            double nh = a.headingRad + cmd[2] * h;
            boolean closer = Math.hypot(nx - us.xM(), ny - us.yM()) < Math.hypot(a.xM - us.xM(), a.yM - us.yM());
            if (closer && ContactJudge.overlap(us.xM(), us.yM(), us.headingRad(), ContactJudge.HALF + BLOCK_GAP_M, nx,
                    ny, nh, a.halfSideM)) {
                // a box never pushes: it waits where it is (the stand-in for a robot that gives way or is blocked); a
                // move away from us is always allowed, so a box and our robot never wait on each other for good
                if (Double.isNaN(since[0])) {
                    since[0] = tS;
                } else if (tS - since[0] >= BLOCK_TURN_S && a.policy instanceof Patrol) {
                    ((Patrol) a.policy).turnBack();
                    since[0] = Double.NaN;
                }
                cmd[0] = 0.0;
                cmd[1] = 0.0;
                cmd[2] = 0.0;
                nx = a.xM;
                ny = a.yM;
                nh = a.headingRad;
            } else {
                since[0] = Double.NaN;
            }
            a.vxMps = cmd[0];
            a.vyMps = cmd[1];
            a.omegaRadPerS = cmd[2];
            a.xM = nx;
            a.yM = ny;
            a.headingRad = nh;
        }
    }

    @Override
    public int agentCount() {
        return agents.size();
    }

    @Override
    public SimAgent agent(int i) {
        return agents.get(i);
    }

    /**
     * A defender that patrols between two points at {@code speed} (m/s), pausing {@code pauseS} at each end: it crosses
     * our lanes and stops on them, the case the stationary-defender and yield rules are for. Blocked by us for
     * {@link #BLOCK_TURN_S} it turns back.
     */
    public static AgentPolicy patrol(double x0, double y0, double x1, double y1, double speed, double pauseS) {
        return new Patrol(x0, y0, x1, y1, speed, pauseS);
    }

    static final class Patrol implements AgentPolicy {
        private final double x0;
        private final double y0;
        private final double x1;
        private final double y1;
        private final double speed;
        private final double pauseS;
        private boolean toEnd = true;
        private double pausedUntil = Double.NEGATIVE_INFINITY;

        Patrol(double x0, double y0, double x1, double y1, double speed, double pauseS) {
            this.x0 = x0;
            this.y0 = y0;
            this.x1 = x1;
            this.y1 = y1;
            this.speed = speed;
            this.pauseS = pauseS;
        }

        void turnBack() {
            toEnd = !toEnd;
        }

        @Override
        public void command(SimAgent self, SimWorld world, double tS, double[] out) {
            out[2] = 0.0;
            if (tS < pausedUntil) {
                out[0] = 0.0;
                out[1] = 0.0;
                return;
            }
            double tx = toEnd ? x1 : x0;
            double ty = toEnd ? y1 : y0;
            double dx = tx - self.xM;
            double dy = ty - self.yM;
            double d = Math.hypot(dx, dy);
            if (d < 0.03) {
                toEnd = !toEnd;
                pausedUntil = tS + pauseS;
                out[0] = 0.0;
                out[1] = 0.0;
                return;
            }
            out[0] = speed * dx / d;
            out[1] = speed * dy / d;
        }
    }
}
