package org.firstinspires.ftc.teamcode.sim.shot;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.junit.Test;

public class CellContactTest {
    private static final double RHO = org.firstinspires.ftc.teamcode.shot.AirSpec.seaLevel().rhoKgM3;

    private static final double RB = 0.0356;
    private static final double K = 0.635;

    @Test
    public void headOnBounce() {
        double[] s = {0, 0, RB, 0, 0, -3.0, 0, 0, 0};
        boolean grip = CellContact.impulse(s, 0, 0, 1, RB, K, 0.6, 0.5);
        assertTrue(grip);                                         // no sliding at all: grips trivially
        assertEquals(1.8, s[5], 1e-12);
        assertEquals(0.0, s[3], 1e-12);
        assertEquals(0.0, s[7], 1e-12);
    }

    /** v_t' = v_t / (1 + k), and the ball rolls (v_t' = w r). */
    @Test
    public void gripKnownAnswer() {
        double[] s = {0, 0, RB, 2.0, 0, -3.0, 0, 0, 0};
        boolean grip = CellContact.impulse(s, 0, 0, 1, RB, K, 0.5, 0.8);
        assertTrue(grip);
        assertEquals(2.0 / (1.0 + K), s[3], 1e-12);
        assertEquals(1.5, s[5], 1e-12);
        // zero when rolling
        double cpx = s[3] + s[7] * (-RB);
        assertEquals(0.0, cpx, 1e-12);
    }

    /** The friction impulse is capped at mu (1 + e) |v_n|. */
    @Test
    public void slideKnownAnswer() {
        double[] s = {0, 0, RB, 4.0, 0, -1.0, 0, 0, 0};
        double mu = 0.1;
        double e = 0.5;
        boolean grip = CellContact.impulse(s, 0, 0, 1, RB, K, e, mu);
        assertFalse(grip);
        assertEquals(4.0 - mu * (1.0 + e) * 1.0, s[3], 1e-12);
        assertEquals(0.5, s[5], 1e-12);
        // the spin gains the friction impulse's torque: dw = r * J_t / (k r^2)
        assertEquals(mu * (1.0 + e) / (K * RB), s[7], 1e-9);  // topspin for +x travel
    }

    @Test
    public void slowContactRests() {
        double[] s = {0, 0, RB, 0, 0, -0.05, 0, 0, 0};
        CellContact.impulse(s, 0, 0, 1, RB, K, 0.6, 0.5);
        assertEquals(0.0, s[5], 1e-12);
    }

    @Test
    public void leavingBallUntouched() {
        double[] s = {0, 0, RB, 1, 0, 2.0, 0, 0, 0};
        assertFalse(CellContact.impulse(s, 0, 0, 1, RB, K, 0.6, 0.5));
        assertEquals(2.0, s[5], 0.0);
        assertEquals(1.0, s[3], 0.0);
    }

    /** Built from {@code FieldConfig} at a test spot. */
    private static CellContact.Cell cell() {
        double cx = 1.5;
        double pivotY = 1.8;
        int outSign = -1;
        double tilt = FieldConfig.HIVE_CELL_OPENING_TILT_RAD;
        double lipOut = FieldConfig.HIVE_AIM_OUT_M
                + (FieldConfig.HIVE_AIM_Z_M - FieldConfig.HIVE_CELL_LIP_Z_M) / StrictMath.tan(tilt);
        return new CellContact.Cell(cx, pivotY, outSign, lipOut, FieldConfig.HIVE_CELL_LIP_Z_M, tilt,
                FieldConfig.HIVE_CELL_OPENING_WIDTH_M, FieldConfig.HIVE_CELL_OPENING_SIDE_M,
                FieldConfig.HIVE_CELL_OPENING_PEAK_M, FieldConfig.HIVE_CELL_DEPTH_M, cx,
                pivotY + outSign * FieldConfig.HIVE_AIM_OUT_M, FieldConfig.HIVE_AIM_Z_M);
    }

    /** Built from {@code FieldConfig}, its axis at (1.0, 1.0). */
    private static CellContact.Flower flower() {
        return new CellContact.Flower(1.0, 1.0, FieldConfig.FLOWER_TOP_RING_TOP_M, 0.5 * FieldConfig.FLOWER_TOP_OPENING_M,
                FieldConfig.FLOWER_TOP_RING_DEPTH_M, FieldConfig.FLOWER_BACKSTOP_HEIGHT_M, 0.0);
    }

    private static CellContact scene(CellContact.Cell c) {
        CellContact sc = new CellContact();
        c.addTo(sc, ShotTruthWorld.COR_CELL, ShotTruthWorld.MU_CELL);
        sc.add(new ContactShape.Ground(0.0, ShotTruthWorld.COR_TILE, ShotTruthWorld.MU_TILE));
        return sc;
    }

    private static TruthFlight pollen() {
        return new TruthFlight().ball(0.025, FieldConfig.PIECE_POLLEN_DIAMETER_M, 0.5, 0.0, 0.0, K, RHO, 9.80665);
    }

    @Test
    public void ballThroughOpeningSettles() {
        CellContact.Cell c = cell();
        CellContact sc = scene(c);
        TruthFlight f = pollen();
        // moving inward (+y) and down at about 35 deg
        double h = 0.12;
        double x = c.lx + h * c.hx;
        double y = c.ly + h * c.hy;
        double z = c.lz + h * c.hz;
        f.launch(x, y - 0.25, z + 0.18, 0, 2.0, -1.4, 0, 0, 0);
        CellContact.Result r = sc.flyCell(f, c, 3.0, new CellContact.Result());
        assertTrue("outcome " + r.outcome, r.made);
        assertTrue(r.crossed && r.crossedInside);
    }

    @Test
    public void shortBallLandsOnTiles() {
        CellContact.Cell c = cell();
        CellContact sc = scene(c);
        TruthFlight f = pollen();
        f.launch(c.lx, c.ly - 1.2, 0.5, 0, 1.0, 1.0, 0, 0, 0);
        CellContact.Result r = sc.flyCell(f, c, 3.0, new CellContact.Result());
        assertFalse(r.made);
        assertTrue("outcome " + r.outcome, r.outcome == CellContact.Outcome.SHORT
                || r.outcome == CellContact.Outcome.LOW);
    }

    /** A rim contact does not score. */
    @Test
    public void lipRimBouncesOut() {
        CellContact.Cell c = cell();
        CellContact sc = scene(c);
        TruthFlight f = pollen();
        f.launch(c.lx, c.ly - 0.02, c.lz + 0.3, 0, 0, 0, 0, 0, 0);
        CellContact.Result r = sc.flyCell(f, c, 3.0, new CellContact.Result());
        assertFalse(r.made);
        assertTrue(r.contacts >= 1);
    }

    /** The swept test catches a 15 m/s edge-on hit on a thin rib. */
    @Test
    public void fastHitOnThinRibIsCaught() {
        CellContact sc = new CellContact();
        // a 3 mm vertical rib, seen edge-on
        sc.add(new ContactShape.Plate("rib", CellContact.RIB_RADIUS_M, 0.5, 0.3,
                0.0, -0.05, 0.0, 0.0, 0.05, 0.0, 0.0, 0.05, 0.5, 0.0, -0.05, 0.5));
        TruthFlight f = pollen();
        f.launch(-0.3, 0.0, 0.25, 15.0, 0.0, 0.0, 0, 0, 0);
        for (int i = 0; i < 200; i++) {
            sc.advance(f, TruthFlight.STEP_S);
            assertTrue("never passes through the rib", f.s[0] < -RB);
        }
        assertTrue(sc.contacts >= 1);
        assertTrue(sc.sweptSteps > 0);
        assertTrue(f.s[3] < 0.0);
    }

    @Test
    public void flowerLob() {
        CellContact.Flower fl = flower();
        CellContact sc = new CellContact();
        fl.addTo(sc, ShotTruthWorld.COR_FLOWER, ShotTruthWorld.MU_FLOWER);
        sc.add(new ContactShape.Ground(0.0, ShotTruthWorld.COR_TILE, ShotTruthWorld.MU_TILE));
        TruthFlight f = new TruthFlight().ball(0.043, FieldConfig.PIECE_NECTAR_DIAMETER_M, 0.5, 0.0, 0.0, 0.641, RHO, 9.80665);
        // NECTAR must come in near the axis
        f.launch(1.0, 1.0, 0.75, 0.0, 0.0, -1.0, 0, 0, 0);
        CellContact.Result r = sc.flyFlower(f, fl, 2.0, new CellContact.Result());
        assertTrue("outcome " + r.outcome, r.made);
        f.launch(1.2, 1.0, 0.75, 0.0, 0.0, -1.0, 0, 0, 0);
        r = sc.flyFlower(f, fl, 2.0, new CellContact.Result());
        assertFalse(r.made);
    }

    @Test
    public void backstopCatchesLongLob() {
        CellContact.Flower fl = flower();
        CellContact sc = new CellContact();
        fl.addTo(sc, ShotTruthWorld.COR_FLOWER, ShotTruthWorld.MU_FLOWER);
        TruthFlight f = new TruthFlight().ball(0.043, FieldConfig.PIECE_NECTAR_DIAMETER_M, 0.5, 0.0, 0.0, 0.641, RHO, 9.80665);
        // moving toward the wall (+x) just above the ring top
        f.launch(0.98, 1.0, FieldConfig.FLOWER_TOP_RING_TOP_M + 0.02, 1.0, 0.0, -0.2, 0, 0, 0);
        CellContact.Result r = sc.flyFlower(f, fl, 1.0, new CellContact.Result());
        assertTrue(r.contacts >= 1);
    }
}
