package org.firstinspires.ftc.teamcode.sim.view;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.logging.AScopeFrame;
import org.firstinspires.ftc.teamcode.sim.ball.Hives;
import org.junit.Test;

/**
 * {@code HiveViewTest} (SIM-3D-DESIGN 3.4, 5.3, 10.3; the viewer contract G47): each HIVE's angle
 * ({@code AScope/Field/Elements/hive*}) at both stops and level is {@code phi = -s * halfSwing}, a right-hand rotation
 * about the axis from the red HIVE's pivot toward the blue one's, so -0.5236 rad raises the audience-side CELL and
 * +0.5236 the rear one; a HIVE model's pose (for a custom viewer asset) is the manual pivot in frame A and
 * {@code Rotation3d(phi, 0, PI / 2)}. The half swing is {@code hive.halfSwing} from data/field.json
 * ({@link Hives#HALF_SWING_RAD}, 30 deg) unless the local override names another.
 */
public class HiveViewTest {
    private static final double EPS = 1e-12;

    @Test
    public void halfSwingIsTheFieldValueAndTheContractStop() {
        assertEquals(FieldConfig.HIVE_HALF_SWING_RAD, Hives.HALF_SWING_RAD, 0.0);
        assertEquals(StrictMath.toRadians(30.0), Hives.HALF_SWING_RAD, EPS);
        assertEquals("the G47 stop", 0.5236, Hives.HALF_SWING_RAD, 1e-4);
        assertTrue(HiveView.manual().isManual());
        assertFalse(new HiveView(AScopeFrame.manual(), StrictMath.toRadians(10.0)).isManual());
    }

    @Test
    public void contractAnglesAtBothStopsFollowTheRightHandRule() {
        HiveView v = HiveView.manual();
        double stop = StrictMath.toRadians(30.0);
        assertEquals("AUD UP", -stop, v.angle(1.0), EPS);
        assertEquals("REAR UP", stop, v.angle(-1.0), EPS);
        assertEquals("level is +0.0", 0L, Double.doubleToRawLongBits(v.angle(0.0)));
        // the axis from the red pivot toward the blue pivot, in frame P
        double[] red = new double[3];
        double[] blue = new double[3];
        HiveView.pivotP(Hives.RED, red);
        HiveView.pivotP(Hives.BLUE, blue);
        double[] axis = {blue[0] - red[0], blue[1] - red[1], blue[2] - red[2]};
        double len = StrictMath.sqrt(axis[0] * axis[0] + axis[1] * axis[1] + axis[2] * axis[2]);
        for (int i = 0; i < 3; i++) {
            axis[i] /= len;
        }
        double[] audience = {0.0, -0.4, 0.0}; // from the pivot toward the audience wall (-y_P)
        double[] rear = {0.0, 0.4, 0.0};
        // at the AUD UP stop (-0.5236) the audience-side CELL is up and the rear one down; at +0.5236 the other way
        assertTrue(rodrigues(axis, v.angle(1.0), audience)[2] > 0.0);
        assertTrue(rodrigues(axis, v.angle(1.0), rear)[2] < 0.0);
        assertTrue(rodrigues(axis, v.angle(-1.0), rear)[2] > 0.0);
        assertTrue(rodrigues(axis, v.angle(-1.0), audience)[2] < 0.0);
        assertEquals(0.4 * StrictMath.sin(stop), rodrigues(axis, -stop, audience)[2], EPS);
    }

    /** {@code v} turned by {@code angle} about the unit {@code axis}, right-hand rule. */
    private static double[] rodrigues(double[] k, double angle, double[] v) {
        double c = StrictMath.cos(angle);
        double sn = StrictMath.sin(angle);
        double dot = k[0] * v[0] + k[1] * v[1] + k[2] * v[2];
        double[] cross = {k[1] * v[2] - k[2] * v[1], k[2] * v[0] - k[0] * v[2], k[0] * v[1] - k[1] * v[0]};
        double[] out = new double[3];
        for (int i = 0; i < 3; i++) {
            out[i] = v[i] * c + cross[i] * sn + k[i] * dot * (1.0 - c);
        }
        return out;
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
