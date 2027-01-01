package org.firstinspires.ftc.teamcode.sim.view;

/**
 * Drawn roll of floor balls: the ball world slides in 2D, so rolling without slip is integrated per view frame,
 * turning {@code |d| / r} about {@code z x d}.
 */
public final class RollIntegrator {
    private final double[] q;
    private final double[] lastX;
    private final double[] lastY;
    private final boolean[] known;

    public RollIntegrator(int slots) {
        q = new double[4 * slots];
        lastX = new double[slots];
        lastY = new double[slots];
        known = new boolean[slots];
        for (int i = 0; i < slots; i++) {
            reset(i);
        }
    }

    /** A new ball in slot {@code i}: identity orientation, no last position. */
    public void reset(int i) {
        q[4 * i] = 1.0;
        q[4 * i + 1] = 0.0;
        q[4 * i + 2] = 0.0;
        q[4 * i + 3] = 0.0;
        known[i] = false;
    }

    /** Slot {@code i} is now at (x, y) (m) and rolls on the floor with radius {@code r} (m). */
    public void roll(int i, double x, double y, double r) {
        if (known[i]) {
            double dx = x - lastX[i];
            double dy = y - lastY[i];
            double d = Math.sqrt(dx * dx + dy * dy);
            if (d > 1e-9 && r > 0.0) {
                double ang = d / r;
                // axis z x d_hat = (-dy, dx, 0) / d
                double h = 0.5 * ang;
                double sn = StrictMath.sin(h) / d;
                rotate(i, StrictMath.cos(h), -dy * sn, dx * sn, 0.0);
            }
        }
        lastX[i] = x;
        lastY[i] = y;
        known[i] = true;
    }

    /** Slot {@code i} moved without rolling (in the robot, in flight, placed): keeps its orientation. */
    public void carry(int i, double x, double y) {
        lastX[i] = x;
        lastY[i] = y;
        known[i] = true;
    }

    /** Slot {@code i} spins at (wx, wy, wz) (rad/s) for {@code dt} s. */
    public void spin(int i, double wx, double wy, double wz, double dt) {
        double w = Math.sqrt(wx * wx + wy * wy + wz * wz);
        if (w * dt > 1e-9) {
            double sn = StrictMath.sin(0.5 * w * dt) / w;
            rotate(i, StrictMath.cos(0.5 * w * dt), wx * sn, wy * sn, wz * sn);
        }
    }

    public double w(int i) {
        return q[4 * i];
    }

    public double x(int i) {
        return q[4 * i + 1];
    }

    public double y(int i) {
        return q[4 * i + 2];
    }

    public double z(int i) {
        return q[4 * i + 3];
    }

    /** q_i = dq * q_i, renormalized. */
    private void rotate(int i, double w, double x, double y, double z) {
        int o = 4 * i;
        double w2 = q[o];
        double x2 = q[o + 1];
        double y2 = q[o + 2];
        double z2 = q[o + 3];
        double nw = w * w2 - x * x2 - y * y2 - z * z2;
        double nx = w * x2 + x * w2 + y * z2 - z * y2;
        double ny = w * y2 - x * z2 + y * w2 + z * x2;
        double nz = w * z2 + x * y2 - y * x2 + z * w2;
        double n = Math.sqrt(nw * nw + nx * nx + ny * ny + nz * nz);
        q[o] = nw / n;
        q[o + 1] = nx / n;
        q[o + 2] = ny / n;
        q[o + 3] = nz / n;
    }
}
