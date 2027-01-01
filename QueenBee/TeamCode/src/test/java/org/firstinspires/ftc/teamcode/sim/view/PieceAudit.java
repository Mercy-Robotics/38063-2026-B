package org.firstinspires.ftc.teamcode.sim.view;

import org.firstinspires.ftc.teamcode.sim.SimChassis;
import org.firstinspires.ftc.teamcode.sim.ball.Ball;
import org.firstinspires.ftc.teamcode.sim.ball.BallWorld;

/**
 * Checks the drawn balls of a physical match, frame by frame: none moves farther than its own speed carries it, and none
 * is in a solid or another ball by more than {@link #DEEP_M}.
 */
public final class PieceAudit {
    /** Contacts give this much (m). */
    public static final double DEEP_M = 0.005;
    /** A frame's move past speed times time (m): contact corrections and a speed that peaks inside the frame. */
    public static final double JUMP_M = 0.02;
    /** The fastest a ball moves inside our robot (m/s), robot-relative. */
    private static final double PATH_MPS = 7.0;

    private final double[] lastX = new double[BallWorld.CAPACITY];
    private final double[] lastY = new double[BallWorld.CAPACITY];
    private final double[] lastZ = new double[BallWorld.CAPACITY];
    private final double[] lastV = new double[BallWorld.CAPACITY];
    private final int[] lastId = new int[BallWorld.CAPACITY];
    private final double[] px = new double[BallWorld.CAPACITY * 4];
    private final Ball[] seen = new Ball[BallWorld.CAPACITY];
    private long lastNs;
    private long startNs = Long.MIN_VALUE;

    public long frames;
    /** Ball-frames that broke a rule. */
    public int jumps;
    public int deep;
    /** The worst of each (m), and what it was. */
    public double worstJumpM;
    public double worstDeepM;
    private String jumpText = "";
    private String deepText = "";

    /** One frame of {@code w} as {@code l} drew it. */
    public void tick(BallWorld w, PieceLayout l, SimChassis c, long tNs) {
        if (w.air() == null) {
            return;
        }
        if (startNs == Long.MIN_VALUE) {
            startNs = tNs;
            lastNs = tNs;
        }
        frames++;
        double dt = (tNs - lastNs) * 1e-9;
        double robot = Math.hypot(c.vxMps, c.vyMps) + 0.35 * Math.abs(c.omegaRadPerS) + PATH_MPS;
        int n = 0;
        for (int k = 0; k < PieceLayout.KINDS; k++) {
            for (int j = 0; j < l.n[k]; j++) {
                int i = l.slots[k][j];
                if (i < 0) {
                    continue;
                }
                Ball b = w.ball(i);
                double x = l.pos[k][3 * j];
                double y = l.pos[k][3 * j + 1];
                double z = l.pos[k][3 * j + 2];
                boolean path = b.where == Ball.Where.PATH;
                double v = path ? robot : b.speedMps();
                if (lastId[i] == l.ids[k][j]) {
                    double d = Math.sqrt((x - lastX[i]) * (x - lastX[i]) + (y - lastY[i]) * (y - lastY[i])
                            + (z - lastZ[i]) * (z - lastZ[i])) - Math.max(v, lastV[i]) * dt;
                    jumps += d > JUMP_M ? 1 : 0;
                    if (d > worstJumpM) {
                        worstJumpM = d;
                        jumpText = at(b, x, y, z, tNs);
                    }
                }
                lastId[i] = l.ids[k][j];
                lastX[i] = x;
                lastY[i] = y;
                lastZ[i] = z;
                lastV[i] = v;
                double in = path ? 0.0 : w.depth(b);
                for (int m = 0; m < n; m++) {
                    double dx = x - px[3 * m];
                    double dy = y - px[3 * m + 1];
                    double dz = z - px[3 * m + 2];
                    in = Math.max(in, b.radius() + seen[m].radius() - Math.sqrt(dx * dx + dy * dy + dz * dz));
                }
                px[3 * n] = x;
                px[3 * n + 1] = y;
                px[3 * n + 2] = z;
                seen[n++] = b;
                deep += in > DEEP_M ? 1 : 0;
                if (in > worstDeepM) {
                    worstDeepM = in;
                    deepText = at(b, x, y, z, tNs);
                }
            }
        }
        lastNs = tNs;
    }

    private String at(Ball b, double x, double y, double z, long tNs) {
        return String.format(" (%s ball %d at %.2f s, %.3f %.3f %.3f)", b.where, b.id, (tNs - startNs) * 1e-9, x, y, z);
    }

    public String report() {
        return String.format("BALL CHECK %d frames: %d jumps, worst %.1f mm past its speed%s; %d overlaps over %.0f mm, worst"
                + " %.1f mm%s", frames, jumps, 1000.0 * worstJumpM, jumpText, deep, 1000.0 * DEEP_M, 1000.0 * worstDeepM, deepText);
    }
}
