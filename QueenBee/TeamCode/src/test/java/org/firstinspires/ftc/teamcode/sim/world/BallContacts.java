package org.firstinspires.ftc.teamcode.sim.world;

import org.firstinspires.ftc.teamcode.sim.SimTruth;
import org.firstinspires.ftc.teamcode.sim.ball.Ball;
import org.firstinspires.ftc.teamcode.sim.ball.BallWorld;

/**
 * Floor-ball contact in the {@link Arena}: agents push balls (or take them), balls bounce off the HIVE base and the FLOWER
 * pipes, and hit each other. Rolling and our own robot's shape are the {@link BallWorld}'s, and so is every hit
 * of a live ball: here an agent can only take it.
 */
final class BallContacts {
    /** Restitution, ball on ball, ball on a static element, and ball on an agent. */
    private static final double COR = 0.6;
    private static final double STATIC_COR = 0.4;
    private static final double AGENT_COR = 0.3;

    private final BallWorld balls;
    /** Per box: center x, y, half x, half y. */
    private final double[] hiveBox;
    private final int hiveCount;
    /** Per pipe: center x, y, radius. */
    private final double[] pipes;
    int captures;

    BallContacts(BallWorld balls, double[] hiveBox, int hiveCount, double[] pipes) {
        this.balls = balls;
        this.hiveBox = hiveBox;
        this.hiveCount = hiveCount;
        this.pipes = pipes;
    }

    /**
     * One physics step of the balls on the floor; an agent with its intake on may take one. The robots, the field, and the
     * balls push each other until nothing moves, the field last: what is left over is in a robot, and presses on it.
     */
    void step(SimAgent[] agents, int agentCount, double h) {
        int n = balls.size();
        for (int it = 0; it < PASSES; it++) {
            double moved = 0.0;
            for (int i = 0; i < n; i++) {
                Ball b = balls.ball(i);
                fromX[i] = b.x;
                fromY[i] = b.y;
                if (b.where != Ball.Where.FLOOR) {
                    continue;
                }
                if (it > 0 && !b.live()) {
                    balls.robotOnBall(b);
                }
                agentsOnBall(b, agents, agentCount, it == 0);
            }
            balls.mouthBalls(false);
            findPairs(n);
            for (int k = 0; k < pairs; k++) {
                ballOnBall(balls.ball(pairA[k]), balls.ball(pairB[k]));
            }
            for (int i = 0; i < n; i++) {
                Ball b = balls.ball(i);
                if (b.where == Ball.Where.FLOOR && !b.live()) {
                    hiveOnBall(b);
                    BallWorld.keepInFieldPhysical(b);
                    moved = Math.max(moved, Math.abs(b.x - fromX[i]) + Math.abs(b.y - fromY[i]));
                }
            }
            if (moved < 2e-5) {
                break;
            }
        }
        balls.presses = 0;
        balls.mouthBalls(true);
        for (int i = 0; i < n; i++) {
            Ball b = balls.ball(i);
            if (b.where != Ball.Where.FLOOR) {
                b.wasX = Double.NaN;
                continue;
            }
            balls.pressUs(b);
            for (int j = 0; j < agentCount; j++) {
                if (outOfAgent(b, agents[j])) {
                    balls.press(j + 1, -out[0], -out[1], b.x - b.radius() * out[0], b.y - b.radius() * out[1], out[2]);
                }
            }
            if (b.live()) {
                b.wasX = Double.NaN;
                continue;
            }
            // a ball that a robot pushed has the speed it was pushed at
            double vx = (b.x - b.wasX) / h;
            double vy = (b.y - b.wasY) / h;
            if (b.driven && Ball.pushed(vx, vy, b.vx, b.vy)) {
                double keep = Ball.keep(Math.hypot(vx, vy), b.vx, b.vy);
                b.vx = keep * vx;
                b.vy = keep * vy;
            }
            b.driven = false;
            b.wasX = b.x;
            b.wasY = b.y;
        }
    }

    private static final int PASSES = 12;
    /** Balls with this gap (m) or less are a pair; the list is made again once a ball moved half of it. */
    private static final double PAIR_GAP_M = 0.03;
    private final int[] pairA = new int[BallWorld.CAPACITY * (BallWorld.CAPACITY - 1) / 2];
    private final int[] pairB = new int[pairA.length];
    private int pairs;
    private int pairedCount = -1;
    /** Where each rolling ball was when the pairs were made; NaN when it was not one. */
    private final double[] pairX = new double[BallWorld.CAPACITY];
    private final double[] pairY = new double[BallWorld.CAPACITY];

    /** The pairs of rolling balls near enough to touch, in index order. */
    private void findPairs(int n) {
        boolean same = n == pairedCount;
        for (int i = 0; i < n && same; i++) {
            Ball b = balls.ball(i);
            boolean rolls = b.where == Ball.Where.FLOOR && !b.live();
            same = rolls ? Math.abs(b.x - pairX[i]) + Math.abs(b.y - pairY[i]) <= 0.5 * PAIR_GAP_M : Double.isNaN(pairX[i]);
        }
        if (same) {
            return;
        }
        pairedCount = n;
        pairs = 0;
        for (int i = 0; i < n; i++) {
            Ball b = balls.ball(i);
            boolean rolls = b.where == Ball.Where.FLOOR && !b.live();
            pairX[i] = rolls ? b.x : Double.NaN;
            pairY[i] = b.y;
        }
        for (int i = 0; i < n; i++) {
            for (int j = i + 1; j < n; j++) {
                double reach = balls.ball(i).radius() + balls.ball(j).radius() + PAIR_GAP_M;
                if (Math.abs(pairX[i] - pairX[j]) < reach && Math.abs(pairY[i] - pairY[j]) < reach) {
                    pairA[pairs] = i;
                    pairB[pairs++] = j;
                }
            }
        }
    }

    private final double[] fromX = new double[BallWorld.CAPACITY];
    private final double[] fromY = new double[BallWorld.CAPACITY];
    private final double[] out = new double[3];

    /** The way out of agent {@code a} for {@code b} (field frame) and the depth. */
    private boolean outOfAgent(Ball b, SimAgent a) {
        double dx = b.x - a.xM;
        double dy = b.y - a.yM;
        double lim = 1.5 * (a.halfSideM + b.radius());
        if (Math.abs(dx) > lim || Math.abs(dy) > lim || b.z > SimTruth.OTHER_TOP_M) {
            return false;
        }
        double c = StrictMath.cos(a.headingRad);
        double s = StrictMath.sin(a.headingRad);
        if (!BallWorld.outOfBox(c * dx + s * dy, -s * dx + c * dy, a.halfSideM, b.radius(), out)) {
            return false;
        }
        double nx = c * out[0] - s * out[1];
        out[1] = s * out[0] + c * out[1];
        out[0] = nx;
        return true;
    }

    private static void ballOnBall(Ball p, Ball q) {
        double dx = q.x - p.x;
        double dy = q.y - p.y;
        double rr = p.radius() + q.radius();
        if (Math.abs(dx) >= rr || Math.abs(dy) >= rr) {
            return;
        }
        double d2 = dx * dx + dy * dy;
        if (d2 >= rr * rr) {
            return;
        }
        double d = Math.sqrt(d2);
        double nx = d > 1e-12 ? dx / d : 1.0;
        double ny = d > 1e-12 ? dy / d : 0.0;
        double ip = 1.0 / p.massKg();
        double iq = 1.0 / q.massKg();
        double vn = (q.vx - p.vx) * nx + (q.vy - p.vy) * ny;
        if (vn < 0.0) {
            double imp = -(1.0 + COR) * vn / (ip + iq);
            p.vx -= imp * ip * nx;
            p.vy -= imp * ip * ny;
            q.vx += imp * iq * nx;
            q.vy += imp * iq * ny;
        }
        p.driven |= q.driven;
        q.driven |= p.driven;
        double over = rr - d;
        double sp = over * ip / (ip + iq);
        double sq = over * iq / (ip + iq);
        p.x -= sp * nx;
        p.y -= sp * ny;
        q.x += sq * nx;
        q.y += sq * ny;
    }

    /** The agents push (or take) floor ball {@code b}. */
    private void agentsOnBall(Ball b, SimAgent[] agents, int count, boolean take) {
        double r = b.radius();
        for (int j = 0; j < count; j++) {
            SimAgent a = agents[j];
            double dx = b.x - a.xM;
            double dy = b.y - a.yM;
            double lim = a.halfSideM + r;
            if (Math.abs(dx) > lim * 1.5 || Math.abs(dy) > lim * 1.5) {
                continue;
            }
            double c = StrictMath.cos(a.headingRad);
            double s = StrictMath.sin(a.headingRad);
            double fx = c * dx + s * dy;
            double fy = -s * dx + c * dy;
            // the intake mouth on the front face
            if (take && a.intakeOn && fx >= a.halfSideM - 0.03 && fx <= a.halfSideM + r + 0.02
                    && Math.abs(fy) <= a.halfSideM - 0.02 && a.policy instanceof Arena.Collector) {
                Arena.Collector col = (Arena.Collector) a.policy;
                if (col.wants(a, b) && balls.agentCapture(b)) {
                    a.held++;
                    captures++;
                    col.captured(a, b);
                    return;
                }
            }
            if (b.live()) {
                continue;
            }
            if (outOfAgent(b, a)) {
                b.driven = true;
                b.x += out[2] * out[0];
                b.y += out[2] * out[1];
                BallWorld.bounce(b, out[0], out[1], a.vxMps - a.omegaRadPerS * (b.y - a.yM),
                        a.vyMps + a.omegaRadPerS * (b.x - a.xM), AGENT_COR);
            }
        }
    }

    /** Floor ball {@code b} against the HIVE base boxes and the FLOWER pipes (static). */
    private void hiveOnBall(Ball b) {
        double r = b.radius();
        for (int i = 0; i < hiveCount; i++) {
            double cx = hiveBox[4 * i];
            double cy = hiveBox[4 * i + 1];
            double hx = hiveBox[4 * i + 2];
            double hy = hiveBox[4 * i + 3];
            double c = SimTruth.frameCos;
            double s = SimTruth.frameSin;
            double fx = c * (b.x - cx) + s * (b.y - cy);
            double fy = -s * (b.x - cx) + c * (b.y - cy);
            if (Math.abs(fx) >= hx + r || Math.abs(fy) >= hy + r) {
                continue;
            }
            double qx = Math.max(-hx, Math.min(hx, fx));
            double qy = Math.max(-hy, Math.min(hy, fy));
            double ex = fx - qx;
            double ey = fy - qy;
            double e2 = ex * ex + ey * ey;
            double nx;
            double ny;
            if (e2 > 1e-18) {
                double e = Math.sqrt(e2);
                if (e >= r) {
                    continue;
                }
                nx = ex / e;
                ny = ey / e;
                fx = qx + nx * r;
                fy = qy + ny * r;
            } else {
                double px = hx - Math.abs(fx);
                double py = hy - Math.abs(fy);
                if (px < py) {
                    nx = fx < 0.0 ? -1.0 : 1.0;
                    ny = 0.0;
                    fx = nx * (hx + r);
                } else {
                    nx = 0.0;
                    ny = fy < 0.0 ? -1.0 : 1.0;
                    fy = ny * (hy + r);
                }
            }
            b.x = cx + c * fx - s * fy;
            b.y = cy + s * fx + c * fy;
            BallWorld.bounce(b, c * nx - s * ny, s * nx + c * ny, 0.0, 0.0, STATIC_COR);
        }
        for (int i = 0; i < 4; i++) {
            double dx = b.x - pipes[3 * i];
            double dy = b.y - pipes[3 * i + 1];
            double rr = r + pipes[3 * i + 2];
            double d2 = dx * dx + dy * dy;
            if (d2 >= rr * rr) {
                continue;
            }
            double d = Math.sqrt(d2);
            double nx = d > 1e-12 ? dx / d : 1.0;
            double ny = d > 1e-12 ? dy / d : 0.0;
            b.x = pipes[3 * i] + nx * rr;
            b.y = pipes[3 * i + 1] + ny * rr;
            BallWorld.bounce(b, nx, ny, 0.0, 0.0, STATIC_COR);
        }
    }
}
