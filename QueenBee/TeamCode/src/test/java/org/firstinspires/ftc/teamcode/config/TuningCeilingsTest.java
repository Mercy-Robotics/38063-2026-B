package org.firstinspires.ftc.teamcode.config;

import org.firstinspires.ftc.teamcode.core.SoftLimits;
import org.firstinspires.ftc.teamcode.drive.AccelCaps;
import org.firstinspires.ftc.teamcode.subsystems.TurretWrap;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import com.kinetic.KineticTunable;

import java.lang.reflect.Field;
import java.lang.reflect.Modifier;
import java.util.ArrayList;
import java.util.List;

import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.junit.Test;

/**
 * C15: every {@link QbTuning} scalar range sits inside the config's physical limits and the
 * user's ceilings, and the TeleOp acceleration cap stays under the ceilings for every allowed tune of the values it is
 * computed from. The robot enforces the {@code @KineticTunable} range; this test keeps the range itself honest. The aliased
 * finals are checked against the stops they must sit inside. Limits of this check: a
 * {@code double[][]} range applies to every element, so for the shot tables only the default rows are checked per column,
 * and the {@code DISABLE_} flags are left to the pre-match check, which lists them in red.
 */
public class TuningCeilingsTest {
    private static final double EPS = 1e-9;

    @Test
    public void everyTunableHasARangeThatHoldsItsDefault() throws IllegalAccessException {
        List<String> bad = new ArrayList<>();
        int n = 0;
        for (Class<?> c : QbTuning.class.getDeclaredClasses()) {
            for (Field f : c.getDeclaredFields()) {
                int m = f.getModifiers();
                if (!Modifier.isPublic(m) || !Modifier.isStatic(m) || Modifier.isFinal(m)) {
                    continue;
                }
                n++;
                String name = c.getSimpleName() + "." + f.getName();
                KineticTunable t = f.getAnnotation(KineticTunable.class);
                if (t == null) {
                    bad.add(name + " is tunable but has no @KineticTunable");
                    continue;
                }
                Class<?> type = f.getType();
                if (type == double.class || type == int.class) {
                    double v = ((Number) f.get(null)).doubleValue();
                    if (!(t.min() <= v && v <= t.max())) {
                        bad.add(name + " default " + v + " is outside its range " + t.min() + " to " + t.max());
                    }
                    if (Double.isInfinite(t.min()) || Double.isInfinite(t.max())) {
                        bad.add(name + " has an open range");
                    }
                }
            }
        }
        assertTrue("a small live set (" + n + ")", n >= 55 && n <= 75);
        if (!bad.isEmpty()) {
            fail(String.join("\n", bad));
        }
    }

    @Test
    public void teleOpCapsStayUnderTheUserCeilings() throws ReflectiveOperationException {
        double down = QbConfig.Drive.ACCEL_CAP_LIFT_DOWN_G;
        double up = QbConfig.Drive.ACCEL_CAP_LIFT_UP_G;
        assertEquals("the user's lift-down ceiling", 0.328, down, EPS);
        assertEquals("the user's lift-up ceiling", 0.284, up, EPS);
        assertCeiling(QbTuning.DriveAccel.class, "CAP_LIFT_DOWN_G", down);
        assertCeiling(QbTuning.DriveAccel.class, "CAP_LIFT_UP_G", up);
    }

    @Test
    public void effectiveAccelCapStaysUnderTheCeilingsForEveryAllowedTune() throws ReflectiveOperationException {
        // AccelCaps' power step is cap x g x dt / FULL_POWER_SPEED_MPS, so the real acceleration is
        // cap x (real full-power speed / FULL_POWER_SPEED_MPS). The real speed never passes the motor free speed.
        double freeMps = QbConfig.Drive.MOTOR_FREE_RAD_PER_S * QbConfig.Drive.MOTOR_TO_WHEEL_RATIO
                * QbConfig.Drive.WHEEL_DIAMETER_M / 2.0;
        assertEquals("312 rpm on 104 mm wheels", 1.70, freeMps, 0.005);
        double worst = freeMps / AccelCaps.FULL_POWER_SPEED_MPS;
        assertTrue("FULL_POWER_SPEED_MPS " + AccelCaps.FULL_POWER_SPEED_MPS + " is under the free speed " + freeMps, worst <= 1.0 + EPS);
        double[][] pairs = {
                {tunable(QbTuning.DriveAccel.class, "CAP_LIFT_DOWN_G").max(), QbConfig.Drive.ACCEL_CAP_LIFT_DOWN_G},
                {tunable(QbTuning.DriveAccel.class, "CAP_LIFT_UP_G").max(), QbConfig.Drive.ACCEL_CAP_LIFT_UP_G},
        };
        for (double[] p : pairs) {
            assertTrue("effective cap " + p[0] * worst + " g is above the " + p[1] + " g ceiling", p[0] * worst <= p[1] + EPS);
        }
    }

    @Test
    public void shotHeadingAtTurretZeroMatchesRobotGeometry() {
        // Two homes for one fact until SHOT_FORWARD_AT_ZERO_DEG leaves QbTuning: they must agree.
        double geometryDeg = Math.toDegrees(RobotGeometry.shotHeadingRobotRad(0.0));
        double diff = Math.IEEEremainder(TurretWrap.SHOT_FORWARD_AT_ZERO_DEG - geometryDeg, 360.0);
        assertEquals(0.0, diff, 1e-9);
    }

    @Test
    public void turretLimitsStayInsideTheHardStop() throws ReflectiveOperationException {
        double hard = QbConfig.Turret.HARD_STOP_DEG;
        assertEquals(hard, TurretWrap.HARD_LIMIT_DEG, EPS);
        double inside = hard - TurretWrap.SOFT_MARGIN_DEG;
        assertTrue(TurretWrap.SOFT_MARGIN_DEG > 0);
        assertTrue(TurretWrap.SOFT_LIMIT_DEG <= inside + EPS);
        assertTrue("the idle limit default sits inside the soft limit default",
                TurretWrap.IDLE_LIMIT_DEG <= TurretWrap.SOFT_LIMIT_DEG);
    }

    @Test
    public void liftTargetsStayInsideTheSoftLimitsAndTheTravel() throws ReflectiveOperationException {
        double travelMm = QbConfig.Lift.TRAVEL_M * 1000.0;
        double lowMm = QbConfig.Lift.SOFT_LOW_M * 1000.0;
        double highMm = QbConfig.Lift.SOFT_HIGH_M * 1000.0;
        assertTrue(0.0 <= lowMm && lowMm < highMm && highMm <= travelMm);
        for (String name : new String[] {"DOWN_MM", "UP_MM"}) {
            KineticTunable t = tunable(QbTuning.Lift.class, name);
            assertTrue(name + " min " + t.min() + " is below the soft low " + lowMm, t.min() >= lowMm - EPS);
            assertTrue(name + " max " + t.max() + " is above the soft high " + highMm, t.max() <= highMm + EPS);
        }
    }

    @Test
    public void servoPositionRangesStayInsideTheirSoftLimits() throws ReflectiveOperationException {
        assertInside(QbTuning.Escapement.class, "CLAMPED_DEG",
                SoftLimits.ESCAPEMENT_OPEN_STOP_DEG + SoftLimits.ESCAPEMENT_STOP_MARGIN_DEG,
                SoftLimits.ESCAPEMENT_CLAMPED_STOP_DEG - SoftLimits.ESCAPEMENT_STOP_MARGIN_DEG);
    }

    private static KineticTunable tunable(Class<?> c, String name) throws NoSuchFieldException {
        KineticTunable t = c.getField(name).getAnnotation(KineticTunable.class);
        assertNotNull(c.getSimpleName() + "." + name + " has no @KineticTunable", t);
        return t;
    }

    /** The range's max (and so the default) is at or under the ceiling. */
    private static void assertCeiling(Class<?> c, String name, double ceiling) throws ReflectiveOperationException {
        KineticTunable t = tunable(c, name);
        assertTrue(c.getSimpleName() + "." + name + " max " + t.max() + " is above the " + ceiling + " ceiling",
                t.max() <= ceiling + EPS);
        double v = c.getField(name).getDouble(null);
        assertTrue(c.getSimpleName() + "." + name + " default " + v + " is above the " + ceiling + " ceiling",
                v <= ceiling + EPS);
    }

    private static void assertInside(Class<?> c, String name, double lo, double hi) throws ReflectiveOperationException {
        KineticTunable t = tunable(c, name);
        assertTrue(c.getSimpleName() + "." + name + " range " + t.min() + " to " + t.max() + " leaves " + lo + " to " + hi,
                t.min() >= lo - EPS && t.max() <= hi + EPS);
    }
}
