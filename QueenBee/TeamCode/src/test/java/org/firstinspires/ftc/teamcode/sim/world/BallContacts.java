package org.firstinspires.ftc.teamcode.sim.world;

import org.firstinspires.ftc.teamcode.sim.SimTruth;
import org.firstinspires.ftc.teamcode.sim.ball.Ball;
import org.firstinspires.ftc.teamcode.sim.ball.BallWorld;

/**
 * Floor-ball contact in the {@link Arena}: agents push balls (or take them), balls bounce off the HIVE base and the FLOWER
 * pipes, and hit each other. Rolling, the walls, and our own robot's push are the {@link BallWorld}'s, and so is every hit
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

    /** One physics step of the balls on the floor; an agent with its intake on may take one. */
    void step(SimAgent[] agents, int agentCount) {
        int n = balls.size();
        for (int i = 0; i < n; i++) {
            Ball b = balls.ball(i);
            if (b.where != Ball.Where.FLOOR) {
                continue;
            }
            if (!agentsOnBall(b, agents, agentCount) && !b.live()) {
                hiveOnBall(b);
            }
        }
        for (int i = 0; i < n; i++) {
            Ball p = balls.ball(i);
            if (p.where != Ball.Where.FLOOR || p.live()) {
                continue;
            }
            for (int j = i + 1; j < n; j++) {
                Ball q = balls.ball(j);
                if (q.where == Ball.Where.FLOOR && !q.live()) {
                    ballOnBall(p, q);
                }
            }
        }
        for (int i = 0; i < n; i++) {
            Ball b = balls.ball(i);
            if (b.where == Ball.Where.FLOOR && !b.live()) {
                BallWorld.keepInFieldPhysical(b);
            }
        }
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
        double over = rr - d;
        double sp = over * ip / (ip + iq);
        double sq = over * iq / (ip + iq);
        p.x -= sp * nx;
        p.y -= sp * ny;
        q.x += sq * nx;
        q.y += sq * ny;
    }

    /** The agents push (or take) floor ball {@code b}; true when an agent took it. */
    private boolean agentsOnBall(Ball b, SimAgent[] agents, int count) {
        double r = b.radius();
        for (int j = 0; j < count; j++) {
            SimAgent a = agents[j];
            double c = StrictMath.cos(a.headingRad);
            double s = StrictMath.sin(a.headingRad);
            double dx = b.x - a.xM;
            double dy = b.y - a.yM;
            double lim = a.halfSideM + r;
            if (Math.abs(dx) > lim * 1.5 || Math.abs(dy) > lim * 1.5) {
                continue;
            }
            double fx = c * dx + s * dy;
            double fy = -s * dx + c * dy;
            // the intake mouth on the front face
            if (a.intakeOn && fx >= a.halfSideM - 0.03 && fx <= a.halfSideM + r + 0.02
                    && Math.abs(fy) <= a.halfSideM - 0.02 && a.policy instanceof Arena.Collector) {
                Arena.Collector col = (Arena.Collector) a.policy;
                if (col.wants(a, b) && balls.agentCapture(b)) {
                    a.held++;
                    captures++;
                    col.captured(a, b);
                    return true;
                }
            }
            if (b.live()) {
                continue;
            }
            double h = a.halfSideM;
            double qx = Math.max(-h, Math.min(h, fx));
            double qy = Math.max(-h, Math.min(h, fy));
            double ex = fx - qx;
            double ey = fy - qy;
            double e2 = ex * ex + ey * ey;
            double nlx;
            double nly;
            double lx;
            double ly;
            if (e2 > 1e-18) {
                double e = Math.sqrt(e2);
                if (e >= r) {
                    continue;
                }
                nlx = ex / e;
                nly = ey / e;
                lx = qx + nlx * r;
                ly = qy + nly * r;
            } else {
                double px = h - Math.abs(fx);
                double py = h - Math.abs(fy);
                if (px < py) {
                    nlx = fx < 0.0 ? -1.0 : 1.0;
                    nly = 0.0;
                    lx = nlx * (h + r);
                    ly = fy;
                } else {
                    nlx = 0.0;
                    nly = fy < 0.0 ? -1.0 : 1.0;
                    lx = fx;
                    ly = nly * (h + r);
                }
            }
            b.x = a.xM + c * lx - s * ly;
            b.y = a.yM + s * lx + c * ly;
            double rx = b.x - a.xM;
            double ry = b.y - a.yM;
            double sx = a.vxMps - a.omegaRadPerS * ry;
            double sy = a.vyMps + a.omegaRadPerS * rx;
            BallWorld.bounce(b, c * nlx - s * nly, s * nlx + c * nly, sx, sy, AGENT_COR);
        }
        return false;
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
