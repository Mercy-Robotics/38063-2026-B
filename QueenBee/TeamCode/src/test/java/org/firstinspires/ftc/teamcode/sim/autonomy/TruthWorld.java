package org.firstinspires.ftc.teamcode.sim.autonomy;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.sim.SimWorld;
import org.firstinspires.ftc.teamcode.sim.ball.Ball;
import org.firstinspires.ftc.teamcode.sim.ball.BallWorld;
import org.firstinspires.ftc.teamcode.sim.world.SimAgent;
import org.firstinspires.ftc.teamcode.world.BallKind;
import org.firstinspires.ftc.teamcode.world.TrackKind;
import org.firstinspires.ftc.teamcode.world.WorldStep;
import org.firstinspires.ftc.teamcode.world.WorldTable;
import org.firstinspires.ftc.teamcode.world.WorldView;

/**
 * Oracle perception for the autonomy sims (AUTONOMY.md 12.2, until lane B's world model and sim cameras land): the
 * world step reads the sim's truth (floor balls, the arena's robots) instead of the cameras. Every ball on the floor is
 * seen with confidence 1, every robot with its true pose and velocity. The scores this gives are an upper bound on what
 * real perception gives; the report says so. Bound to its sim after the runner is built ({@link #bind}).
 */
public final class TruthWorld implements WorldStep {
    private final WorldTable table = new WorldTable();
    private SimWorld world;
    private BallWorld balls;
    private Alliance ours = Alliance.RED;
    private boolean audienceUp = true;
    private final double[] stillS = new double[WorldView.MAX_ROBOTS];
    private double lastS = Double.NaN;

    /** The sim this world reads. */
    public void bind(SimWorld w, Alliance ours, boolean ourUpIsAudience) {
        this.world = w;
        this.balls = w.balls();
        this.ours = ours;
        this.audienceUp = ourUpIsAudience;
    }

    @Override
    public void update(Inputs in, RobotState state, LoopContext ctx) {
        if (world == null) {
            return;
        }
        double dt = Double.isNaN(lastS) ? 0.0 : Math.max(0.0, ctx.tS - lastS);
        lastS = ctx.tS;
        int n = 0;
        for (int i = 0; i < balls.size() && n < WorldView.MAX_BALLS; i++) {
            Ball b = balls.ball(i);
            if (b.where != Ball.Where.FLOOR) {
                continue;
            }
            table.ballX[n] = b.x;
            table.ballY[n] = b.y;
            table.ballKind[n] = b.piece == Ball.POLLEN ? BallKind.POLLEN
                    : b.color == Alliance.RED ? BallKind.NECTAR_RED : BallKind.NECTAR_BLUE;
            table.ballConf[n] = 1.0;
            table.ballSigma[n] = 0.01;
            table.ballSource[n] = 0;
            table.ballGroup[n] = -1;
            table.ballLastSeenS[n] = ctx.tS;
            n++;
        }
        table.ballCount = n;
        int r = 0;
        for (int i = 0; i < world.arena.agentCount() && r < WorldView.MAX_ROBOTS; i++) {
            SimAgent a = world.arena.agent(i);
            table.robotX[r] = a.xM;
            table.robotY[r] = a.yM;
            table.robotVx[r] = a.vxMps;
            table.robotVy[r] = a.vyMps;
            table.robotRadius[r] = a.halfSideM * Math.sqrt(2.0);   // the circle around the square: any heading
            table.robotSigma[r] = 0.02;
            table.robotKind[r] = a.partner ? TrackKind.PARTNER : TrackKind.OPPONENT;
            table.robotConf[r] = 1.0;
            stillS[r] = Math.hypot(a.vxMps, a.vyMps) < 0.05 ? stillS[r] + dt : 0.0;
            table.robotStationaryS[r] = stillS[r];
            r++;
        }
        table.robotCount = r;
        table.ourUpIsAudience = audienceUp;
        table.frameAgeS = 0.0;
        table.worldVersion++;
    }

    @Override
    public WorldView view() {
        return table;
    }
}
