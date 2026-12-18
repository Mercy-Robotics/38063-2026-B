package org.firstinspires.ftc.teamcode.sim.world;

import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.sim.SimWorld;
import org.firstinspires.ftc.teamcode.sim.ball.Ball;
import org.firstinspires.ftc.teamcode.sim.ball.BallWorld;

/**
 * CYCLER (AUTONOMY.md 11.1, TeleOp traffic): collects the nearest floor balls it may take (POLLEN and its own NECTAR,
 * never an opponent NECTAR: G408), up to 4 (G407), drives around the HIVE frame to its shooting spot, shoots one ball
 * every {@link #shotPeriodS} at its alliance's up CELL (in with {@link #hitRate}, drawn from the arena's seeded stream;
 * a miss drops near the HIVE base), and parks at {@link #parkAtS}. A ball it cannot reach in {@link #giveUpS} is skipped
 * for {@link #skipS}. Deterministic from the arena seed; no allocation per step.
 */
public final class Cycler implements AgentPolicy, Arena.Collector {
    private static final int SEEK = 0;
    private static final int GO = 1;
    private static final int SHOOT = 2;

    public final double shootX;
    public final double shootY;
    public final double shootHeading;
    public final double parkX;
    public final double parkY;
    public final double parkHeading;
    /** Match time it starts (s; it holds still before) and parks (s). */
    public double startS;
    public double parkAtS;
    public double shotPeriodS = 0.6;
    public double hitRate = 0.8;
    public double maxMps = 1.2;
    public double giveUpS = 4.0;
    public double skipS = 10.0;

    private int state = SEEK;
    private int target = -1;
    private double targetSinceS;
    private double nextShotS;
    private final int[] heldPiece = new int[4];
    private final Alliance[] heldColor = new Alliance[4];
    private int heldN;
    private final double[] skipUntil = new double[BallWorld.CAPACITY];
    private final double[] scratch = new double[2];
    /** Shots fired. */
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
        for (int i = 0; i < skipUntil.length; i++) {
            skipUntil[i] = Double.NEGATIVE_INFINITY;
        }
    }

    /** Balls held now. */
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
            Steer.around(self, parkX, parkY, parkHeading, maxMps, out, scratch);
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
                    Steer.around(self, shootX, shootY, shootHeading, maxMps, out, scratch);
                    return;
                }
                a.intake(self, true);
                double th = StrictMath.atan2(b.y - self.yM, b.x - self.xM);
                Steer.around(self, b.x, b.y, th, maxMps, out, scratch);
                return;
            }
            case GO:
                a.intake(self, false);
                Steer.around(self, shootX, shootY, shootHeading, maxMps, out, scratch);
                if (Steer.at(self, shootX, shootY, shootHeading, 0.06, 0.3)) {
                    state = SHOOT;
                    nextShotS = tS + shotPeriodS;
                }
                return;
            default:
                Steer.to(self, shootX, shootY, shootHeading, maxMps, out);
                if (tS >= nextShotS && heldN > 0) {
                    heldN--;
                    self.held = Math.max(0, self.held - 1);
                    shots++;
                    a.agentShoot(self, heldPiece[heldN], heldColor[heldN], hitRate);
                    nextShotS += shotPeriodS;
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
            if (t.where == Ball.Where.FLOOR && tS - targetSinceS < giveUpS) {
                return t;
            }
            if (t.where == Ball.Where.FLOOR) {
                skipUntil[target] = tS + skipS;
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
