package org.firstinspires.ftc.teamcode.sim.world;

import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.sim.SimWorld;
import org.firstinspires.ftc.teamcode.sim.ball.Ball;
import org.firstinspires.ftc.teamcode.sim.ball.BallWorld;

/**
 * Collects the nearest floor balls it may take (POLLEN and its own NECTAR, G408), up to 4 (G407), shoots them one by one at
 * its alliance's up CELL from its shooting spot, and parks at {@link #parkAtS}.
 */
public final class Cycler implements AgentPolicy, Arena.Collector {
    private static final int SEEK = 0;
    private static final int GO = 1;
    private static final int SHOOT = 2;

    private final double shootX;
    private final double shootY;
    private final double shootHeading;
    private final double parkX;
    private final double parkY;
    private final double parkHeading;
    /** Match time it starts (it holds still before) and parks. */
    private final double startS;
    private final double parkAtS;
    private static final double SHOT_PERIOD_S = 0.6;
    private static final double HIT_RATE = 0.8;
    private static final double MAX_MPS = 1.2;
    /** A ball not reached in this time is skipped for a while. */
    private static final double GIVE_UP_S = 4.0;
    private static final double SKIP_S = 10.0;

    private int state = SEEK;
    private int target = -1;
    private double targetSinceS;
    private double nextShotS;
    private final int[] heldPiece = new int[4];
    private final Alliance[] heldColor = new Alliance[4];
    private int heldN;
    private final double[] skipUntil = new double[BallWorld.CAPACITY];
    private final double[] scratch = new double[2];
    public int shots;

    public Cycler(double shootX, double shootY, double shootHeading, double parkX, double parkY, double parkHeading,
                  double startS, double parkAtS) {
        this.shootX = shootX;
        this.shootY = shootY;
        this.shootHeading = shootHeading;
        this.parkX = parkX;
        this.parkY = parkY;
        this.parkHeading = parkHeading;
        this.startS = startS;
        this.parkAtS = parkAtS;
        java.util.Arrays.fill(skipUntil, Double.NEGATIVE_INFINITY);
    }

    public int held() {
        return heldN;
    }

    @Override
    public boolean wants(SimAgent self, Ball b) {
        if (heldN >= 4 || state != SEEK) {
            return false;
        }
        return b.piece == Ball.POLLEN || b.color == (self.red ? Alliance.RED : Alliance.BLUE);
    }

    @Override
    public void captured(SimAgent self, Ball b) {
        heldPiece[heldN] = b.piece;
        heldColor[heldN] = b.color;
        heldN++;
        target = -1;
    }

    @Override
    public void command(SimAgent self, SimWorld world, double tS, double[] out) {
        Arena a = Arena.of(world);
        if (tS < startS) {
            a.intake(self, false);
            Steer.hold(out);
            return;
        }
        if (tS >= parkAtS) {
            a.intake(self, false);
            Steer.around(self, parkX, parkY, parkHeading, MAX_MPS, out, scratch);
            return;
        }
        BallWorld bw = a.balls();
        switch (state) {
            case SEEK: {
                Ball b = bw == null || heldN >= 4 ? null : pick(self, bw, tS);
                if (b == null) {
                    if (heldN > 0) {
                        state = GO;
                    }
                    a.intake(self, false);
                    Steer.around(self, shootX, shootY, shootHeading, MAX_MPS, out, scratch);
                    return;
                }
                a.intake(self, true);
                double th = StrictMath.atan2(b.y - self.yM, b.x - self.xM);
                Steer.around(self, b.x, b.y, th, MAX_MPS, out, scratch);
                return;
            }
            case GO:
                a.intake(self, false);
                Steer.around(self, shootX, shootY, shootHeading, MAX_MPS, out, scratch);
                if (Steer.at(self, shootX, shootY, shootHeading, 0.06, 0.3)) {
                    state = SHOOT;
                    nextShotS = tS + SHOT_PERIOD_S;
                }
                return;
            default:
                Steer.to(self, shootX, shootY, shootHeading, MAX_MPS, out);
                if (tS >= nextShotS && heldN > 0) {
                    heldN--;
                    self.held = Math.max(0, self.held - 1);
                    shots++;
                    a.agentShoot(self, heldPiece[heldN], heldColor[heldN], HIT_RATE);
                    nextShotS += SHOT_PERIOD_S;
                }
                if (heldN == 0) {
                    state = SEEK;
                }
        }
    }

    /** The current target if still on the floor and not given up; else the nearest wanted floor ball (or null). */
    private Ball pick(SimAgent self, BallWorld bw, double tS) {
        if (target >= 0) {
            Ball t = bw.ball(target);
            if (t.where == Ball.Where.FLOOR && tS - targetSinceS < GIVE_UP_S) {
                return t;
            }
            if (t.where == Ball.Where.FLOOR) {
                skipUntil[target] = tS + SKIP_S;
            }
            target = -1;
        }
        double best = Double.POSITIVE_INFINITY;
        int bi = -1;
        for (int i = 0; i < bw.size(); i++) {
            Ball b = bw.ball(i);
            if (b.where != Ball.Where.FLOOR || tS < skipUntil[i] || !wants(self, b)) {
                continue;
            }
            double d = Math.hypot(b.x - self.xM, b.y - self.yM);
            if (d < best) {
                best = d;
                bi = i;
            }
        }
        if (bi < 0) {
            return null;
        }
        target = bi;
        targetSinceS = tS;
        return bw.ball(bi);
    }
}
