package org.firstinspires.ftc.teamcode.shot;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.math.Vec3;
import org.junit.Test;

/**
 * M4-PLAN.md 1.1, SHOT-PHYSICS.md 5.5: the release point from the {@code QbConfig.ShotGeometry} tables at hood 45 to
 * 80 deg, lift down and raised, turret -190 to +190 deg; the line-of-centers formula as a 2 mm cross-check; the lever
 * from the turret axis.
 * <p>
 * The cross-check uses the table's own launch elevation for the formula's angle (the CAD tilts NECTAR's line of centers
 * by the roller's float). The formula's point sits about 2.0 mm from the CAD table along the line of centers at
 * c_p = 3 mm (the CAD takes the gap midpoint; worst 2.01 mm on one axis, 2.04 mm in all): each axis and the distance
 * within 2.5 mm
 * (docs/m4/handoffs-m4-core.md).
 */
public class ReleaseGeometryTest {
    private static final double DEG = Math.PI / 180;

    @Test
    public void tableRowsAndInterpolation() {
        for (int piece = 0; piece < 2; piece++) {
            for (int row = 0; row < QbConfig.ShotGeometry.ROWS; row++) {
                double hood = QbConfig.ShotGeometry.hoodRad(row);
                double x = piece == 0 ? QbConfig.ShotGeometry.pollenReleaseXM(row) : QbConfig.ShotGeometry.nectarReleaseXM(row);
                double z = piece == 0 ? QbConfig.ShotGeometry.pollenReleaseZM(row) : QbConfig.ShotGeometry.nectarReleaseZM(row);
                double e = piece == 0 ? QbConfig.ShotGeometry.pollenElevationRad(row)
                        : QbConfig.ShotGeometry.nectarElevationRad(row);
                assertEquals(x, ReleaseGeometry.releaseXM(piece, hood), 1e-12);
                assertEquals(z, ReleaseGeometry.releaseZM(piece, hood), 1e-12);
                assertEquals(e, ReleaseGeometry.elevationRad(piece, hood), 1e-12);
                assertEquals(hood, ReleaseGeometry.hoodForElevation(piece, e), 1e-9);
            }
            // between rows: linear, and inside the neighbors
            double h = (55.5) * DEG;
            double a = ReleaseGeometry.releaseZM(piece, 55 * DEG);
            double b = ReleaseGeometry.releaseZM(piece, 56 * DEG);
            assertEquals(0.5 * (a + b), ReleaseGeometry.releaseZM(piece, h), 1e-12);
        }
        // the table covers 45 to 80 deg and clamps outside
        assertTrue(ReleaseGeometry.inTable(45 * DEG));
        assertTrue(ReleaseGeometry.inTable(80 * DEG));
        assertFalse(ReleaseGeometry.inTable(44.5 * DEG));
        assertFalse(ReleaseGeometry.inTable(80.5 * DEG));
        assertEquals(ReleaseGeometry.releaseZM(0, 80 * DEG), ReleaseGeometry.releaseZM(0, 85 * DEG), 0.0);
    }

    @Test
    public void formulaCrossCheckWithinTwoAndAHalfMm() {
        double cp = ShotFixtures.params().releaseCompressionM;
        assertEquals(0.003, cp, 0.0);
        double[] f = new double[2];
        double worstAxis = 0;
        double worstDist = 0;
        for (int piece = 0; piece < 2; piece++) {
            double rb = 0.5 * (piece == 0 ? FieldConfig.PIECE_POLLEN_DIAMETER_M : FieldConfig.PIECE_NECTAR_DIAMETER_M);
            for (int row = 0; row < QbConfig.ShotGeometry.ROWS; row++) {
                double hood = QbConfig.ShotGeometry.hoodRad(row);
                ReleaseGeometry.formula(ReleaseGeometry.elevationRad(piece, hood), rb, cp, f);
                double dx = f[0] - ReleaseGeometry.releaseXM(piece, hood);
                double dz = f[1] - ReleaseGeometry.releaseZM(piece, hood);
                worstAxis = Math.max(worstAxis, Math.max(Math.abs(dx), Math.abs(dz)));
                worstDist = Math.max(worstDist, Math.sqrt(dx * dx + dz * dz));
            }
        }
        assertTrue("worst axis " + worstAxis * 1000 + " mm", worstAxis <= 0.0025);
        assertTrue("worst distance " + worstDist * 1000 + " mm", worstDist <= 0.0025);
        // 5.5's worked value: POLLEN at 45 deg, (u, z) = (23.5, 447.5) mm
        ReleaseGeometry.formula(45 * DEG, 0.5 * FieldConfig.PIECE_POLLEN_DIAMETER_M, 0.003, f);
        assertEquals(-0.0235, f[0], 0.0001);
        assertEquals(0.4475, f[1], 0.0001);
    }

    @Test
    public void turretLiftAndPose() {
        Vec3 p = new Vec3();
        Vec3 lever = new Vec3();
        for (int piece = 0; piece < 2; piece++) {
            for (double hoodDegree = 45; hoodDegree <= 80; hoodDegree += 5) {
                double hood = hoodDegree * DEG;
                double x = ReleaseGeometry.releaseXM(piece, hood);
                double z = ReleaseGeometry.releaseZM(piece, hood);
                for (double lift : new double[]{0.0, QbConfig.Lift.TRAVEL_M}) {
                    for (double t = -190; t <= 190; t += 10) {
                        double psi = t * DEG;
                        ReleaseGeometry.pointInRobot(psi, hood, lift, piece, p);
                        ReleaseGeometry.leverFromTurretAxis(psi, hood, lift, piece, lever);
                        assertEquals(QbConfig.Turret.AXIS_X_M + lever.x, p.x, 1e-15);
                        assertEquals(lever.y, p.y, 0.0);
                        assertEquals(z + lift, p.z, 1e-15);
                        // the turret turns the point about its axis: the radius stays the table's |x|
                        assertEquals(Math.abs(x), lever.normXy(), 1e-12);
                        // the release sits behind the axis along the shot (x < 0 in the turret frame): the point is on
                        // the shot side, heading theta + pi + psi
                        double heading = ReleaseGeometry.shotHeadingRad(0.0, psi);
                        assertEquals(-x, lever.x * Math.cos(heading) + lever.y * Math.sin(heading), 1e-12);
                    }
                }
            }
        }
        // turret 0 shoots rearward: the release is behind the axis
        ReleaseGeometry.pointInRobot(0, 55 * DEG, 0, 0, p);
        assertTrue(p.x < QbConfig.Turret.AXIS_X_M);
        // the field point: rotate by theta, add the pose
        Vec3 r = new Vec3();
        Vec3 fpt = new Vec3();
        double theta = 0.8;
        ReleaseGeometry.pointInRobot(0.4, 60 * DEG, 0.05, 1, r);
        ReleaseGeometry.pointInField(1.2, 2.3, theta, 0.4, 60 * DEG, 0.05, 1, fpt);
        assertEquals(1.2 + r.x * Math.cos(theta) - r.y * Math.sin(theta), fpt.x, 1e-12);
        assertEquals(2.3 + r.x * Math.sin(theta) + r.y * Math.cos(theta), fpt.y, 1e-12);
        assertEquals(r.z, fpt.z, 0.0);
    }
}
