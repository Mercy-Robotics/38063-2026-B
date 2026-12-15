package org.firstinspires.ftc.teamcode.sim.view;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.sim.ball.Hives;
import org.junit.Test;

/**
 * {@code HiveViewTest} (SIM-3D-DESIGN 3.4, 5.3, 10.3): each HIVE's {@code AScope/Field/Hive*} pose at both stops and
 * level: the translation is the manual pivot in frame A, the rotation is {@code Rotation3d(phi, 0, PI / 2)} with
 * {@code phi = -s * halfSwing}, and at s = +1 the audience-side CELL is the raised one (at s = -1 the rear one). The
 * half swing comes from data/field.json ({@link Hives#HALF_SWING_RAD}) unless the local override names another.
 */
public class HiveViewTest {
    private static final double EPS = 1e-12;

    @Test
    public void halfSwingComesFromTheFieldTagRows() {
        double up = StrictMath.atan2(FieldConfig.HIVE_TAG_ROW_UP_Z_M - FieldConfig.HIVE_PIVOT_Z_M,
                FieldConfig.HIVE_TAG_ROW_UP_OUT_M);
        double down = StrictMath.atan2(FieldConfig.HIVE_TAG_ROW_DOWN_Z_M - FieldConfig.HIVE_PIVOT_Z_M,
                FieldConfig.HIVE_TAG_ROW_DOWN_OUT_M);
        assertEquals(0.5 * (up - down), Hives.HALF_SWING_RAD, EPS);
        assertTrue(Hives.HALF_SWING_RAD > StrictMath.toRadians(5.0));
        assertTrue(Hives.HALF_SWING_RAD < StrictMath.toRadians(45.0));
        assertTrue(HiveView.manual().isManual());
        assertFalse(new HiveView(AScopeFrame.manual(), StrictMath.toRadians(10.0)).isManual());
    }

    @Test
    public void pivotIsTheManualPivotInFrameA() {
        HiveView v = HiveView.manual();
        double[] pose = new double[7];
        for (int hive = 0; hive < 2; hive++) {
            v.poseA(hive, 0.0, pose);
            double cx = hive == Hives.RED ? FieldConfig.HIVE_RED_CENTER_X_M : FieldConfig.HIVE_BLUE_CENTER_X_M;
            assertEquals(0.0, pose[0], EPS); // the pivot axis runs along x_P at y_P = S/2, which is X_A = 0
            assertEquals(cx - FieldConfig.FIELD_SIZE_M / 2.0, pose[1], EPS);
            assertEquals(FieldConfig.HIVE_PIVOT_Z_M, pose[2], EPS);
        }
        v.poseA(Hives.RED, 1.0, pose);
        assertTrue("the red HIVE is on the red side (-Y_A)", pose[1] < 0.0);
        v.poseA(Hives.BLUE, 1.0, pose);
        assertTrue("the blue HIVE is on the blue side (+Y_A)", pose[1] > 0.0);
    }

    @Test
    public void bothStopsMatchRotation3dRollPitchYaw() {
        for (double half : new double[]{Hives.HALF_SWING_RAD, StrictMath.toRadians(25.0)}) {
            HiveView v = new HiveView(AScopeFrame.manual(), half);
            double[] pose = new double[7];
            for (double s : new double[]{1.0, -1.0, 0.0, 0.4}) {
                double phi = -s * half;
                assertEquals(phi, v.phi(s), EPS);
                v.poseA(Hives.RED, s, pose);
                double[] q = rpyToQuaternion(phi, 0.0, StrictMath.PI / 2.0);
                double c = StrictMath.sqrt(0.5);
                for (int i = 0; i < 4; i++) {
                    assertEquals("s=" + s + " q" + i, q[i], pose[3 + i], EPS);
                }
                // the closed form of ASCOPE notes: (cos(phi/2), sin(phi/2), sin(phi/2), cos(phi/2)) / sqrt 2
                assertEquals(c * StrictMath.cos(phi / 2), pose[3], EPS);
                assertEquals(c * StrictMath.sin(phi / 2), pose[4], EPS);
                assertEquals(c * StrictMath.sin(phi / 2), pose[5], EPS);
                assertEquals(c * StrictMath.cos(phi / 2), pose[6], EPS);
            }
        }
    }

    @Test
    public void plusOneLiftsTheAudienceCellAndMinusOneTheRearCell() {
        HiveView v = HiveView.manual();
        double[] pose = new double[7];
        // model points one unit toward the audience (-y_P) and toward the rear (+y_P) of the pivot
        double[] audience = {0.0, -1.0, 0.0};
        double[] rear = {0.0, 1.0, 0.0};
        v.poseA(Hives.RED, 1.0, pose);
        double[] q = {pose[3], pose[4], pose[5], pose[6]};
        double zAud = AScopeFrameTest.rotate(q, audience)[2];
        double zRear = AScopeFrameTest.rotate(q, rear)[2];
        assertTrue(zAud > 0.0 && zRear < 0.0);
        assertEquals(StrictMath.sin(Hives.HALF_SWING_RAD), zAud, 1e-12);
        v.poseA(Hives.RED, -1.0, pose);
        q = new double[]{pose[3], pose[4], pose[5], pose[6]};
        assertTrue(AScopeFrameTest.rotate(q, rear)[2] > 0.0);
        assertTrue(AScopeFrameTest.rotate(q, audience)[2] < 0.0);
        // level, the model's audience side points along +X_A (X_A = c - y_P)
        v.poseA(Hives.RED, 0.0, pose);
        q = new double[]{pose[3], pose[4], pose[5], pose[6]};
        assertEquals(1.0, AScopeFrameTest.rotate(q, audience)[0], EPS);
    }

    @Test
    public void ridingPointsTurnAboutThePivot() {
        HiveView v = HiveView.manual();
        double[] out = new double[3];
        double mid = FieldConfig.FIELD_SIZE_M / 2.0;
        double z = FieldConfig.HIVE_PIVOT_Z_M;
        // a point at the pivot height on the audience side, placed at s = 0, at s = +1 rises by r sin(half)
        v.ride(Hives.RED, 0.0, 1.0, 1.5, mid - 0.4, z, out, 0);
        assertEquals(1.5, out[0], EPS);
        assertEquals(mid - 0.4 * StrictMath.cos(Hives.HALF_SWING_RAD), out[1], EPS);
        assertEquals(z + 0.4 * StrictMath.sin(Hives.HALF_SWING_RAD), out[2], EPS);
        // the same tip state gives the same point back
        v.ride(Hives.RED, 0.5, 0.5, 1.5, mid - 0.4, z + 0.1, out, 0);
        assertEquals(mid - 0.4, out[1], EPS);
        assertEquals(z + 0.1, out[2], EPS);
    }

    /** WPILib's {@code Rotation3d(roll, pitch, yaw)} quaternion (extrinsic X, then Y, then Z). */
    static double[] rpyToQuaternion(double roll, double pitch, double yaw) {
        double cr = StrictMath.cos(roll * 0.5);
        double sr = StrictMath.sin(roll * 0.5);
        double cp = StrictMath.cos(pitch * 0.5);
        double sp = StrictMath.sin(pitch * 0.5);
        double cy = StrictMath.cos(yaw * 0.5);
        double sy = StrictMath.sin(yaw * 0.5);
        return new double[]{cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
                cr * cp * sy - sr * sp * cy};
    }
}
