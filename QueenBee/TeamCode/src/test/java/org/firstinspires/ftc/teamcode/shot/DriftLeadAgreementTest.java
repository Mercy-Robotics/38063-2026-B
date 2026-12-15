package org.firstinspires.ftc.teamcode.shot;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.math.Vec3;
import org.junit.Test;

/**
 * The drift-time lead (SHOT-PHYSICS.md 10.1; M4-PLAN.md 1.1): a fixed-elevation table shot aimed at the led point
 * {@code C - v_L T}, flown with the launcher's 0.5 m/s sideways velocity added, crosses the CELL plane within 1 cm of
 * the aim point C; without the lead it misses by about {@code v_L T}. The preset shots stay still-only.
 */
public class DriftLeadAgreementTest {
    private static final double DEG = Math.PI / 180.0;

    /** Flies the table shot toward {@code aim} at {@code thetaG}, ground speed {@code vg}, plus the launcher velocity. */
    private static Crossing fly(ShotSurface s, Vec3 p, double ax, double ay, double thetaG, double vg, double vLx,
                                double vLy, ShotTarget t) {
        double h = Math.atan2(ay - p.y, ax - p.x);
        double c = Math.cos(thetaG);
        double usx = vg * c * Math.cos(h);
        double usy = vg * c * Math.sin(h);
        double usz = vg * Math.sin(thetaG);
        double w = s.spinRatio() * vg / s.ball().radiusM;
        FlightModel f = new FlightModel(s.ball(), s.air(), 0.001, 4000);
        f.setRecordHistory(false);
        f.setLaunch(p.x, p.y, p.z, usx + vLx, usy + vLy, usz, w * Math.sin(h), -w * Math.cos(h), 0.0);
        Crossing out = new Crossing();
        assertTrue(f.runToPlane(t.aim, t.normal, 2.0, out));
        return out;
    }

    @Test
    public void leadAgreesWithinOneCentimeterAtHalfAMeterPerSecond() {
        ShotSurface s = ShotFixtures.hive(ShotParams.POLLEN);
        ShotTarget t = ApertureCheckTest.cell();
        DriftLead d = new DriftLead();
        int n = 0;
        for (double range : new double[]{2.0, 2.5, 3.0, 3.5}) {
            for (double thetaDeg : new double[]{55, 65}) {
                for (int side = -1; side <= 1; side += 2) {
                    // the release point straight out from the CELL; the robot moving sideways (across the shot)
                    double hx = t.normal.x;
                    double hy = t.normal.y;
                    double hn = Math.hypot(hx, hy);
                    Vec3 p = new Vec3(t.aim.x + range * hx / hn, t.aim.y + range * hy / hn, 0.45);
                    double vLx = side * 0.5 * -hy / hn;
                    double vLy = side * 0.5 * hx / hn;
                    double th = thetaDeg * DEG;
                    boolean ok = d.lead(s, p.x, p.y, p.z, vLx, vLy, 0.0, t.aim.x, t.aim.y, t.aim.z, th);
                    assertTrue("lead R " + range + " theta " + thetaDeg + " reason " + d.reason, ok);
                    Crossing led = fly(s, p, d.aim.x, d.aim.y, th, d.vgMps, vLx, vLy, t);
                    double miss = Math.hypot(Math.hypot(led.x - t.aim.x, led.y - t.aim.y), led.z - t.aim.z);
                    assertTrue("range " + range + " theta " + thetaDeg + " miss " + miss, miss < 0.01);
                    // without the lead: about v_L T to the side
                    assertTrue(d.lead(s, p.x, p.y, p.z, 0.0, 0.0, 0.0, t.aim.x, t.aim.y, t.aim.z, th));
                    Crossing raw = fly(s, p, t.aim.x, t.aim.y, th, d.vgMps, vLx, vLy, t);
                    double rawMiss = Math.hypot(raw.x - t.aim.x, raw.y - t.aim.y);
                    assertTrue(rawMiss > 0.5 * 0.5 * d.tofS);
                    n++;
                }
            }
        }
        assertTrue(n == 16);
    }

    @Test
    public void presetShotsStayStillOnly() {
        ShotInputs in = new ShotInputs();
        in.velocityValid = true;
        in.vxMps = 0.07;
        assertTrue(DriftLead.stillEnough(in));
        in.vxMps = 0.08;
        assertFalse(DriftLead.stillEnough(in));
        in.vxMps = 0.0;
        in.omegaRadPerS = 16 * DEG;
        assertFalse(DriftLead.stillEnough(in));
        in.omegaRadPerS = 0.0;
        in.velocityValid = false;
        assertFalse(DriftLead.stillEnough(in));
    }
}
