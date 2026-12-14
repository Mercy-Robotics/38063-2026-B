package org.firstinspires.ftc.teamcode.config.generated;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/** QbConfig.ShotGeometry: invariant I12 and the CONFIG-GEN.md 4.8 release-center known answers. */
public class ShotGeometryTest {
    private static final double MM = 1e-3;

    private static int row(double hoodDeg) {
        return (int) Math.round(hoodDeg - QbConfig.ShotGeometry.FIRST_HOOD_DEG);
    }

    @Test
    public void tablesCoverTheHoodStopsInOneDegreeRows() {
        assertEquals(QbConfig.Hood.STOP_LOW_DEG, QbConfig.ShotGeometry.FIRST_HOOD_DEG, 1e-9);
        assertEquals(QbConfig.Hood.STOP_HIGH_DEG,
                QbConfig.ShotGeometry.FIRST_HOOD_DEG + QbConfig.ShotGeometry.ROWS - 1, 1e-9);
    }

    @Test
    public void i12ElevationRisesStrictlyWithTheHood() {
        for (int i = 1; i < QbConfig.ShotGeometry.ROWS; i++) {
            assertTrue(QbConfig.ShotGeometry.pollenElevationRad(i) > QbConfig.ShotGeometry.pollenElevationRad(i - 1));
            assertTrue(QbConfig.ShotGeometry.nectarElevationRad(i) > QbConfig.ShotGeometry.nectarElevationRad(i - 1));
        }
    }

    @Test
    public void i12PollenLeavesWithinHalfADegreeOfTheHood() {
        for (int i = 0; i < QbConfig.ShotGeometry.ROWS; i++) {
            double hood = QbConfig.ShotGeometry.hoodRad(i);
            assertEquals(hood, QbConfig.ShotGeometry.pollenElevationRad(i), Math.toRadians(0.5));
        }
    }

    @Test
    public void i12TheGapSqueezesEachBall() {
        for (int i = 0; i < QbConfig.ShotGeometry.ROWS; i++) {
            assertTrue(QbConfig.ShotGeometry.pollenGapM(i) <= FieldConfig.PIECE_POLLEN_DIAMETER_M - MM);
            assertTrue(QbConfig.ShotGeometry.nectarGapM(i) <= FieldConfig.PIECE_NECTAR_DIAMETER_M - MM);
        }
    }

    @Test
    public void releaseCentersMatchTheKnownAnswers() {
        double tol = 0.006 * MM;
        assertEquals(-6.49 * MM, QbConfig.ShotGeometry.pollenReleaseXM(row(80)), tol);
        assertEquals(410.54 * MM, QbConfig.ShotGeometry.pollenReleaseZM(row(80)), tol);
        assertEquals(-24.96 * MM, QbConfig.ShotGeometry.pollenReleaseXM(row(45)), tol);
        assertEquals(446.03 * MM, QbConfig.ShotGeometry.pollenReleaseZM(row(45)), tol);
        assertEquals(-18.43 * MM, QbConfig.ShotGeometry.nectarReleaseXM(row(45)), tol);
        assertEquals(453.90 * MM, QbConfig.ShotGeometry.nectarReleaseZM(row(45)), tol);
        assertEquals(81.41 * MM, QbConfig.ShotGeometry.nectarGapM(row(45)), tol);
        assertEquals(44.298, Math.toDegrees(QbConfig.ShotGeometry.nectarElevationRad(row(45))), 0.0006);
        assertEquals(61.04 * MM, QbConfig.Shooter.REST_GAP_M, tol);
    }
}
