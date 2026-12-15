package org.firstinspires.ftc.teamcode.shot;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.game.HiveModel;
import org.firstinspires.ftc.teamcode.game.TagMap;
import org.firstinspires.ftc.teamcode.math.Vec3;
import org.junit.Test;

/**
 * ApertureCheck (SHOT-PHYSICS.md 7.2, 7.5; M4-PLAN.md 1.1): each of the 6 make conditions alone; the projected-polygon
 * margins against the 7.2 table within 1 mm; the FLOWER thin-edge window per descent (7.5) and the ring-depth window;
 * {@code bestAimPoint} at INIT.
 */
public class ApertureCheckTest {
    private static final double DEG = Math.PI / 180.0;
    private static final double R_POLLEN = 0.5 * FieldConfig.PIECE_POLLEN_DIAMETER_M;
    private static final double R_NECTAR = 0.5 * FieldConfig.PIECE_NECTAR_DIAMETER_M;

    /** Our audience-up CELL (normal -y, the ball travels +y). */
    static ShotTarget cell() {
        HiveModel h = new HiveModel();
        h.assume(TagMap.HIVE_RED, true);
        ShotTarget t = new ShotTarget();
        h.target(Alliance.RED, 0L, t);
        return t;
    }

    /** A crossing at point {@code p} moving head-on (+y) down at {@code descentRad}, at {@code speed}. */
    static Crossing headOn(Vec3 p, double descentRad, double speed) {
        Crossing c = new Crossing();
        c.found = true;
        c.x = p.x;
        c.y = p.y;
        c.z = p.z;
        c.vx = 0.0;
        c.vy = speed * Math.cos(descentRad);
        c.vz = -speed * Math.sin(descentRad);
        return c;
    }

    /** The point on the CELL's center column {@code h} above the lip along the opening. */
    static Vec3 column(ShotTarget t, double h) {
        return new Vec3(t.origin.x + h * t.heightAxis.x, t.origin.y + h * t.heightAxis.y,
                t.origin.z + h * t.heightAxis.z);
    }

    @Test
    public void marginsMatchThe72Table() {
        double[] descents = {20, 30, 40, 50, 60};
        double[] polVert = {140, 142, 140, 132, 118};
        double[] necVert = {129, 132, 129, 121, 108};
        double[] height = {350, 356, 350, 334, 308};
        ShotTarget t = cell();
        ApertureCheck ap = new ApertureCheck();
        ApertureCheck.Result r = new ApertureCheck.Result();
        for (int i = 0; i < descents.length; i++) {
            double d = descents[i] * DEG;
            for (int k = 0; k < 2; k++) {
                double rb = k == 0 ? R_POLLEN : R_NECTAR;
                ap.evaluate(t, headOn(column(t, 0.12), d, 4.0), rb, r);
                double projHeight = r.mVertPlus + r.mVertMinus + 2 * rb;
                assertEquals("projected height at " + descents[i], height[i] / 1000.0, projHeight, 0.001);
                double halfVert = 0.5 * (r.mVertPlus + r.mVertMinus);
                double halfLat = 0.5 * (r.mLatPlus + r.mLatMinus);
                assertEquals("vertical half-margin " + descents[i], (k == 0 ? polVert[i] : necVert[i]) / 1000.0,
                        halfVert, 0.001);
                assertEquals("lateral half-margin " + descents[i], (k == 0 ? 219 : 209) / 1000.0, halfLat, 0.001);
                // centered on the column: the lateral margins are equal
                assertEquals(r.mLatPlus, r.mLatMinus, 1e-9);
            }
        }
    }

    @Test
    public void aCenteredBallIsAMake() {
        ShotTarget t = cell();
        ApertureCheck.Result r = new ApertureCheck.Result();
        float[] high = {0f, 0f, 3.0f, 0.1f, 0.1f, 3.0f}; // an arc far above the frame legs
        new ApertureCheck().evaluate(t, headOn(column(t, 0.15), 40 * DEG, 4.0), R_POLLEN, high, 2, r);
        assertTrue(r.entering && r.inside && r.betaOk && r.descentOk && r.arriveOk && r.pathClear);
        assertTrue(r.make);
        // beta = 90 - |descent - 30| on the CELL axis
        assertEquals(80 * DEG, r.betaRad, 1e-9);
        assertEquals(40 * DEG, r.descentRad, 1e-9);
    }

    @Test
    public void withoutAnArcThePathFailsClosedWhenThereAreObstacles() {
        ShotTarget t = cell();
        assertTrue(t.obstacleCount > 0);
        ApertureCheck.Result r = new ApertureCheck.Result();
        new ApertureCheck().evaluate(t, headOn(column(t, 0.15), 40 * DEG, 4.0), R_POLLEN, r);
        assertFalse(r.pathClear);
        assertFalse(r.make);
    }

    @Test
    public void eachConditionAloneFails() {
        ShotTarget t = cell();
        ApertureCheck ap = new ApertureCheck();
        ApertureCheck.Result r = new ApertureCheck.Result();
        Vec3 mid = column(t, 0.15);
        // 1 leaving: moving away from the opening (-y) and rising out of it
        Crossing c = headOn(mid, 40 * DEG, 4.0);
        c.vy = -c.vy;
        c.vz = -c.vz;
        ap.evaluate(t, c, R_POLLEN, r);
        assertFalse(r.entering);
        assertFalse(r.make);
        // 2 outside the projected aperture: 0.3 m to the side
        Vec3 side = new Vec3(mid.x + 0.3, mid.y, mid.z);
        ap.evaluate(t, headOn(side, 40 * DEG, 4.0), R_POLLEN, r);
        assertTrue(r.entering && r.betaOk && r.descentOk && r.arriveOk);
        assertFalse(r.inside);
        assertTrue(r.clearanceM < 0.0);
        assertFalse(r.make);
        // 3 entry angle low: a steep side approach (descent 30 deg, 70 deg off the CELL's axis)
        double a = 70 * DEG;
        double dsc = 30 * DEG;
        c = headOn(mid, dsc, 4.0);
        c.vx = 4.0 * Math.cos(dsc) * Math.sin(a);
        c.vy = 4.0 * Math.cos(dsc) * Math.cos(a);
        ap.evaluate(t, c, R_POLLEN, r);
        assertTrue(r.entering && r.descentOk && r.arriveOk && r.inside);
        assertFalse(r.betaOk);
        assertFalse(r.make);
        // 4 descent outside the 20 to 65 window (and rising never counts)
        ap.evaluate(t, headOn(mid, 70 * DEG, 4.0), R_POLLEN, r);
        assertTrue(r.entering && r.betaOk && r.arriveOk);
        assertFalse(r.descentOk);
        ap.evaluate(t, headOn(mid, -10 * DEG, 4.0), R_POLLEN, r);
        assertFalse(r.descentOk);
        // 5 arrival over ARRIVE_MAX (5.5 m/s)
        ap.evaluate(t, headOn(mid, 40 * DEG, 6.0), R_POLLEN, r);
        assertTrue(r.entering && r.inside && r.betaOk && r.descentOk);
        assertFalse(r.arriveOk);
        assertFalse(r.make);
        // 6 path blocked: an arc through a frame leg
        float[] arc = new float[6];
        arc[0] = (float) (t.obsAx[0] - 0.3);
        arc[1] = (float) t.obsAy[0];
        arc[2] = 0.5f;
        arc[3] = (float) (t.obsAx[0] + 0.3);
        arc[4] = (float) t.obsAy[0];
        arc[5] = 0.5f;
        ap.evaluate(t, headOn(mid, 40 * DEG, 4.0), R_POLLEN, arc, 2, r);
        assertTrue(r.entering && r.inside && r.betaOk && r.descentOk && r.arriveOk);
        assertFalse(r.pathClear);
        assertFalse(r.make);
        // a clear arc high above the frame
        arc[2] = 3.0f;
        arc[5] = 3.0f;
        ap.evaluate(t, headOn(mid, 40 * DEG, 4.0), R_POLLEN, arc, 2, r);
        assertTrue(r.pathClear);
        assertTrue(r.make);
    }

    @Test
    public void clearanceIsTheNearestEdgeMinusTheRadius() {
        ShotTarget t = cell();
        ApertureCheck.Result r = new ApertureCheck.Result();
        // 30 deg descent: the path is square to the opening, so the projection is the opening itself
        new ApertureCheck().evaluate(t, headOn(column(t, 0.05), 30 * DEG, 4.0), R_POLLEN, r);
        assertEquals(0.05 - R_POLLEN, r.clearanceM, 1e-9);
        assertEquals(0.05 - R_POLLEN, r.mVertMinus, 1e-9);
    }

    @Test
    public void flowerThinEdgeWindowPerDescent() {
        ShotParams p = ShotFixtures.freshParams();
        ShotTarget t = new ShotTarget();
        FlowerTarget.target(FlowerTarget.REAR, p, t);
        t.ringDepthM = 0.0;
        ApertureCheck ap = new ApertureCheck();
        ApertureCheck.Result r = new ApertureCheck.Result();
        double rr = 0.5 * FieldConfig.FLOWER_TOP_OPENING_M;
        for (double dDeg : new double[]{71, 75, 80, 85}) {
            double d = dDeg * DEG;
            Crossing c = new Crossing();
            c.found = true;
            c.x = t.origin.x;
            c.y = t.origin.y;
            c.z = t.origin.z;
            c.vx = 3.0 * Math.cos(d);
            c.vz = -3.0 * Math.sin(d);
            ap.evaluate(t, c, R_NECTAR, r);
            double window = rr * Math.sin(d) - R_NECTAR; // 50.8 sin(delta) - 45.72 mm
            assertEquals("thin edge at " + dDeg, window, r.mVertPlus, 1e-4);
            assertEquals(window, r.mVertMinus, 1e-4);
            assertEquals(rr - R_NECTAR, r.mLatPlus, 1e-4);
            assertTrue(r.inside);
        }
        // the 7.5 table's thin-edge column
        assertEquals(0.0043, rr * Math.sin(80 * DEG) - R_NECTAR, 0.0001);
        assertEquals(0.0049, rr * Math.sin(85 * DEG) - R_NECTAR, 0.0001);
        assertEquals(0.0033, rr * Math.sin(75 * DEG) - R_NECTAR, 0.0001);
        assertEquals(0.0023, rr * Math.sin(71 * DEG) - R_NECTAR, 0.0001);
    }

    @Test
    public void flowerRingDepthClosesTheWindow() {
        ShotParams p = ShotFixtures.freshParams();
        ShotTarget t = new ShotTarget();
        FlowerTarget.target(FlowerTarget.REAR, p, t);
        double rr = 0.5 * FieldConfig.FLOWER_TOP_OPENING_M;
        double d = 80 * DEG;
        // the depth that closes the bore window alone: 2 tan(delta) (R - r_b), 58 mm at 80 deg (7.5 table)
        double closing = 2.0 * Math.tan(d) * (rr - R_NECTAR);
        assertEquals(0.058, closing, 0.001);
        assertFalse(anyInside(t, d, closing));
        // the check applies the top rim (R - r_b / sin(delta) along the travel) and the bore (R - r_b) together, so
        // the window closes a little before the bore alone would
        double both = Math.tan(d) * (2.0 * rr - R_NECTAR - R_NECTAR / Math.sin(d));
        assertTrue(both < closing);
        assertTrue(anyInside(t, d, 0.95 * both));
        assertFalse(anyInside(t, d, 1.05 * both));
    }

    private static boolean anyInside(ShotTarget base, double d, double depth) {
        ShotTarget t = new ShotTarget();
        t.copyFrom(base);
        t.ringDepthM = depth;
        ApertureCheck ap = new ApertureCheck();
        ApertureCheck.Result r = new ApertureCheck.Result();
        for (double off = -0.02; off <= 0.02; off += 0.0001) {
            Crossing c = new Crossing();
            c.found = true;
            c.x = t.origin.x + off;
            c.y = t.origin.y;
            c.z = t.origin.z;
            c.vx = 3.0 * Math.cos(d);
            c.vz = -3.0 * Math.sin(d);
            ap.evaluate(t, c, R_NECTAR, r);
            if (r.inside) {
                return true;
            }
        }
        return false;
    }

    @Test
    public void bestAimPointAtInit() {
        ShotParams p = ShotFixtures.freshParams();
        ShotUncertainty unc = new ShotUncertainty(p);
        ApertureCheck ap = new ApertureCheck(unc);
        ShotTarget t = cell();
        Vec3 best = new Vec3();
        ap.bestAimPoint(t, R_POLLEN, 0.03, 0.04, 40 * DEG, best);
        // on the center column, inside the opening
        assertEquals(t.origin.x, best.x, 1e-9);
        assertTrue(best.z > FieldConfig.HIVE_CELL_LIP_Z_M + R_POLLEN);
        ApertureCheck.Result r = new ApertureCheck.Result();
        ap.evaluate(t, headOn(best, 40 * DEG, 4.0), R_POLLEN, r);
        double pBest = unc.pMake(r, R_POLLEN, 0.03, 0.04);
        ap.evaluate(t, headOn(t.aim, 40 * DEG, 4.0), R_POLLEN, r);
        double pAim = unc.pMake(r, R_POLLEN, 0.03, 0.04);
        assertTrue(pBest + " >= " + pAim, pBest >= pAim - 1e-9);
        // without an integrator it keeps the aim point
        Vec3 keep = new Vec3();
        new ApertureCheck().bestAimPoint(t, R_POLLEN, 0.03, 0.04, 40 * DEG, keep);
        assertEquals(t.aim.z, keep.z, 0.0);
    }
}
