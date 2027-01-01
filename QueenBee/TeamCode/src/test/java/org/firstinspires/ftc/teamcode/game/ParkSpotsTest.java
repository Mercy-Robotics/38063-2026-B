package org.firstinspires.ftc.teamcode.game;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.junit.Test;

public class ParkSpotsTest {
    private static final double EPS = 1e-9;

    @Test
    public void everySpotIsPartlyInTheZoneAndInsideTheField() {
        double[] p = new double[3];
        for (Alliance a : Alliance.values()) {
            for (int s = 0; s < ParkSpots.COUNT; s++) {
                for (int h = 0; h < ParkSpots.HEADINGS; h++) {
                    ParkSpots.pose(a, s, h, p);
                    assertTrue(a + " " + ParkSpots.name(s), ParkSpots.partlyInZone(a, p[0], p[1]));
                    double half = Math.max(QbConfig.Size.EXTENT_LEFT_M, QbConfig.Size.EXTENT_RIGHT_M);
                    double lo = FieldConfig.FIELD_RAIL_INSET_M;
                    double hi = FieldFrames.SIZE_M - FieldConfig.FIELD_RAIL_INSET_M;
                    assertTrue(p[1] - half >= lo - EPS && p[1] + half <= hi + EPS);
                    assertTrue(p[0] >= lo && p[0] <= hi);
                }
            }
        }
    }

    @Test
    public void theWallSideFaceKeepsItsGap() {
        double[] p = new double[3];
        ParkSpots.pose(Alliance.RED, ParkSpots.MID, 0, p);
        assertEquals(FieldConfig.FIELD_RAIL_INSET_M + ParkSpots.WALL_GAP_M, p[0] - QbConfig.Size.EXTENT_REAR_M, EPS);
        assertEquals(0.0, p[2], EPS);
        ParkSpots.pose(Alliance.RED, ParkSpots.MID, 1, p);
        assertEquals(FieldConfig.FIELD_RAIL_INSET_M + ParkSpots.WALL_GAP_M, p[0] - QbConfig.Size.EXTENT_FRONT_M, EPS);
        assertEquals(Math.PI, p[2], EPS);
    }

    @Test
    public void lowMidHighStepAlongTheWall() {
        double[] lo = new double[3];
        double[] mid = new double[3];
        double[] hi = new double[3];
        ParkSpots.pose(Alliance.RED, ParkSpots.LOW, 0, lo);
        ParkSpots.pose(Alliance.RED, ParkSpots.MID, 0, mid);
        ParkSpots.pose(Alliance.RED, ParkSpots.HIGH, 0, hi);
        assertTrue(lo[1] < mid[1] && mid[1] < hi[1]);
        assertEquals(0.5 * (FieldConfig.ZONE_LOADING_RED_Y_MIN_M + FieldConfig.ZONE_LOADING_RED_Y_MAX_M), mid[1], EPS);
        assertEquals("Plow", ParkSpots.name(ParkSpots.LOW));
    }

    @Test
    public void blueIsRedTurnedHalfATurn() {
        double[] r = new double[3];
        double[] b = new double[3];
        for (int s = 0; s < ParkSpots.COUNT; s++) {
            ParkSpots.pose(Alliance.RED, s, 0, r);
            ParkSpots.pose(Alliance.BLUE, s, 0, b);
            assertEquals(FieldFrames.SIZE_M - r[0], b[0], EPS);
            assertEquals(FieldFrames.SIZE_M - r[1], b[1], EPS);
            assertEquals(Math.PI, Math.abs(FieldFrames.wrapRad(b[2] - r[2])), EPS);
        }
        assertEquals(Math.PI, ParkSpots.approachRad(Alliance.RED), EPS);
        assertEquals(0.0, ParkSpots.approachRad(Alliance.BLUE), EPS);
    }

    @Test
    public void besideACenteredRobotItStaysOnItsOwnSide() {
        double[] p = new double[3];
        double mid = ParkSpots.redY(ParkSpots.MID);
        for (Alliance a : Alliance.values()) {
            double flip = a == Alliance.BLUE ? -1.0 : 1.0;
            for (int side = -1; side <= 1; side += 2) {
                for (double off : new double[] {-0.02, 0.0, 0.02}) {
                    double y = FieldFrames.HALF_M + flip * (mid + off - FieldFrames.HALF_M);
                    ParkSpots.beside(a, 0.3, y, y + flip * side * 0.5, 0.0, p);
                    assertTrue(a + ", centered", flip * side * (p[1] - y) > 0.0);
                    double far = FieldFrames.HALF_M + flip * (mid + side * 0.1 - FieldFrames.HALF_M);
                    ParkSpots.beside(a, 0.3, far, far + flip * side * 0.5, 0.0, p);
                    assertTrue(a + ", the roomier side", flip * side * (p[1] - far) < 0.0);
                }
            }
        }
    }

    @Test
    public void theFallbackStopsAtTheZoneEdgeStillPartlyIn() {
        double[] p = new double[3];
        for (Alliance a : Alliance.values()) {
            ParkSpots.fallback(a, p);
            assertTrue(ParkSpots.partlyInZone(a, p[0], p[1]));
        }
        ParkSpots.fallback(Alliance.RED, p);
        assertEquals(FieldConfig.ZONE_LOADING_RED_X_MAX_M - ParkSpots.FALLBACK_OVERLAP_M,
                p[0] - QbConfig.Size.EXTENT_REAR_M, EPS);
        assertTrue(!ParkSpots.partlyInZone(Alliance.RED, FieldFrames.HALF_M, FieldFrames.HALF_M));
    }
}
