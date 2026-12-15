package org.firstinspires.ftc.teamcode.shot;

/**
 * A test-only reference for the moving shot (M4-PLAN.md 1.1): for a release point, a fixed ground elevation, and a
 * fixed spin vector, Newton's method on the ground launch speed and azimuth (finite-difference Jacobian, a fine RK4
 * step) until the flight crosses the target plane at the aim point. Independent of the shot surface and the solver's
 * candidate search; returns the ground launch velocity and the flight time.
 */
final class NewtonFlightTimeSolver {
    final FlightModel f;
    final Crossing c = new Crossing();
    double vx;
    double vy;
    double vz;
    double tofS;
    int iterations;
    double residualM;

    NewtonFlightTimeSolver(BallSpec ball, AirSpec air, double stepS) {
        f = new FlightModel(ball, air, stepS, 4000);
        f.setRecordHistory(false);
    }

    /**
     * Solves for the launch that crosses the plane (point {@code a}, normal {@code n}) at {@code a}. Starts from speed
     * {@code v0} and azimuth {@code phi0}. Returns true when the miss is under 1e-6 m.
     */
    boolean solve(double px, double py, double pz, double thetaG, double v0, double phi0, double wx, double wy,
                  double wz, double ax, double ay, double az, double nx, double ny, double nz) {
        // the in-plane axes: e1 horizontal in the plane, e2 = n x e1
        double h = Math.sqrt(nx * nx + ny * ny);
        double e1x = h > 1e-9 ? -ny / h : 1.0;
        double e1y = h > 1e-9 ? nx / h : 0.0;
        double e2x = ny * 0.0 - nz * e1y;
        double e2y = nz * e1x - nx * 0.0;
        double e2z = nx * e1y - ny * e1x;
        double v = v0;
        double phi = phi0;
        double[] r = new double[2];
        double[] rv = new double[2];
        double[] rp = new double[2];
        for (iterations = 0; iterations < 30; iterations++) {
            if (!residual(px, py, pz, thetaG, v, phi, wx, wy, wz, ax, ay, az, nx, ny, nz, e1x, e1y, e2x, e2y, e2z, r)) {
                return false;
            }
            residualM = Math.hypot(r[0], r[1]);
            if (residualM < 1e-6) {
                set(thetaG, v, phi);
                tofS = c.tS;
                return true;
            }
            double dv = 1e-4;
            double dp = 1e-5;
            residual(px, py, pz, thetaG, v + dv, phi, wx, wy, wz, ax, ay, az, nx, ny, nz, e1x, e1y, e2x, e2y, e2z, rv);
            residual(px, py, pz, thetaG, v, phi + dp, wx, wy, wz, ax, ay, az, nx, ny, nz, e1x, e1y, e2x, e2y, e2z, rp);
            double j00 = (rv[0] - r[0]) / dv;
            double j10 = (rv[1] - r[1]) / dv;
            double j01 = (rp[0] - r[0]) / dp;
            double j11 = (rp[1] - r[1]) / dp;
            double det = j00 * j11 - j01 * j10;
            if (Math.abs(det) < 1e-12) {
                return false;
            }
            v -= (j11 * r[0] - j01 * r[1]) / det;
            phi -= (-j10 * r[0] + j00 * r[1]) / det;
        }
        return false;
    }

    private void set(double thetaG, double v, double phi) {
        double ct = Math.cos(thetaG);
        vx = v * ct * Math.cos(phi);
        vy = v * ct * Math.sin(phi);
        vz = v * Math.sin(thetaG);
    }

    private boolean residual(double px, double py, double pz, double thetaG, double v, double phi, double wx,
                             double wy, double wz, double ax, double ay, double az, double nx, double ny, double nz,
                             double e1x, double e1y, double e2x, double e2y, double e2z, double[] out) {
        set(thetaG, v, phi);
        f.setLaunch(px, py, pz, vx, vy, vz, wx, wy, wz);
        if (!f.runToPlane(ax, ay, az, nx, ny, nz, 2.0, c) || !c.found) {
            return false;
        }
        double dx = c.x - ax;
        double dy = c.y - ay;
        double dz = c.z - az;
        out[0] = dx * e1x + dy * e1y;
        out[1] = dx * e2x + dy * e2y + dz * e2z;
        return true;
    }
}
