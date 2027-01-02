package org.firstinspires.ftc.teamcode.config.generated;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.io.File;
import java.io.IOException;
import java.lang.reflect.Field;
import java.lang.reflect.Modifier;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.HashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;

import org.junit.Assume;
import org.junit.Test;

/**
 * The config invariants (CONFIG-GEN.md 11.1, I1 to I16), hand-written over the generated QbConfig so a wrong value in
 * the data cannot also write its own test. I11 lives in PortsTest and I12 in ShotGeometryTest. Also C12 (wall lenses
 * on the midlines), C13 (Limelight body minus lens), and the user's rule that the shovel is for FLOWERs only.
 */
public class QbConfigInvariantsTest {
    private static final double EPS = 1e-9;

    @Test
    public void i1TurretLimitsNestInsideTheHardStops() {
        assertTrue(QbConfig.Turret.IDLE_TRACK_LIMIT_DEG < QbConfig.Turret.SOFT_LIMIT_DEG);
        assertTrue(QbConfig.Turret.SOFT_LIMIT_DEG < QbConfig.Turret.HARD_STOP_DEG);
        assertEquals(-QbConfig.Turret.HARD_STOP_DEG, QbConfig.Turret.ZERO_STOP_DEG, EPS);
        assertEquals(QbConfig.Turret.HARD_STOP_DEG, QbConfig.Turret.START_STOP_DEG, EPS);
    }

    @Test
    public void i2HoodLimitsNestInsideTheStops() {
        assertTrue(QbConfig.Hood.STOP_LOW_DEG <= QbConfig.Hood.SOFT_LOW_DEG);
        assertTrue(QbConfig.Hood.SOFT_LOW_DEG < QbConfig.Hood.SOFT_HIGH_DEG);
        assertTrue(QbConfig.Hood.SOFT_HIGH_DEG <= QbConfig.Hood.STOP_HIGH_DEG);
    }

    @Test
    public void i3LiftSoftLimitsSitInsideTheTravel() {
        assertTrue(0.0 <= QbConfig.Lift.SOFT_LOW_M);
        assertTrue(QbConfig.Lift.SOFT_LOW_M < QbConfig.Lift.SOFT_HIGH_M);
        assertTrue(QbConfig.Lift.SOFT_HIGH_M <= QbConfig.Lift.TRAVEL_M);
    }

    @Test
    public void i4RatiosEqualToothCounts() {
        assertEquals((double) QbConfig.Turret.RING_TEETH / QbConfig.Turret.PINION_TEETH, QbConfig.Turret.RATIO, EPS);
        assertEquals(QbConfig.Hood.SECTOR_PITCH_RADIUS_M / (QbConfig.Hood.PINION_PITCH_DIAMETER_M / 2.0),
                QbConfig.Hood.RATIO, EPS);
        assertEquals((double) QbConfig.Intake.ROLLER_TEETH / QbConfig.Intake.JACKSHAFT_TEETH,
                QbConfig.Intake.ROLLER_RATIO, EPS);
        assertEquals((double) QbConfig.Shooter.MOTOR_PULLEY_TEETH / QbConfig.Shooter.MAIN_PULLEY_TEETH,
                QbConfig.Shooter.MAIN_PER_MOTOR_RATIO, EPS);
        assertEquals(QbConfig.Shooter.SURFACE_RATIO, QbConfig.Shooter.ROLLER_PER_MAIN_RATIO
                * QbConfig.Shooter.ROLLER_DIAMETER_M / QbConfig.Shooter.MAIN_WHEEL_DIAMETER_M, 0.005);
    }

    @Test
    public void i5CountsFollowFromTheEncodersAndRatios() {
        assertEquals(QbConfig.Turret.ENCODER_COUNTS_PER_REV * QbConfig.Turret.RATIO / 360.0,
                QbConfig.Turret.COUNTS_PER_DEG, 1e-9);
        assertEquals(QbConfig.Lift.MOTOR_COUNTS_PER_REV / QbConfig.Lift.TRAVEL_PER_PULLEY_TURN_M,
                QbConfig.Lift.COUNTS_PER_M, 1e-6);
        assertEquals(Math.round(QbConfig.Shooter.MOTOR_COUNTS_PER_REV * (double) QbConfig.Shooter.MAIN_PULLEY_TEETH
                / QbConfig.Shooter.MOTOR_PULLEY_TEETH), QbConfig.Shooter.MAIN_COUNTS_PER_REV);
    }

    @Test
    public void i6StartBoxFitsTheSizingCubeWithItsMargin() {
        double cube = QbConfig.Size.RULE_START_CUBE_M - QbConfig.Size.RULE_CLEARANCE_M;
        assertTrue(QbConfig.Size.START_BOX_LENGTH_M <= cube + EPS);
        assertTrue(QbConfig.Size.START_BOX_WIDTH_M <= cube + EPS);
        assertTrue(QbConfig.Size.START_BOX_HEIGHT_M <= cube + EPS);
    }

    @Test
    public void i7InPlaySizeIsInsideTheRuleBox() {
        assertTrue(QbConfig.Size.PLAY_LENGTH_M <= QbConfig.Size.RULE_MAX_LENGTH_M + EPS);
        assertTrue(QbConfig.Size.PLAY_WIDTH_M <= QbConfig.Size.RULE_MAX_WIDTH_M + EPS);
        assertTrue(QbConfig.Size.PLAY_HEIGHT_M <= QbConfig.Size.RULE_MAX_HEIGHT_M + EPS);
    }

    @Test
    public void i8TurretSweepIsInsideItsLimit() {
        assertTrue(QbConfig.Size.TURRET_SWEEP_RADIUS_M <= QbConfig.Size.TURRET_SWEEP_LIMIT_M + EPS);
    }

    @Test
    public void i9WheelsMirrorInYAndThePatternCenterIsTheirMean() {
        assertEquals(QbConfig.Drive.WHEEL_FL_X_M, QbConfig.Drive.WHEEL_FR_X_M, EPS);
        assertEquals(QbConfig.Drive.WHEEL_BL_X_M, QbConfig.Drive.WHEEL_BR_X_M, EPS);
        assertEquals(QbConfig.Drive.WHEEL_FL_Y_M, -QbConfig.Drive.WHEEL_FR_Y_M, EPS);
        assertEquals(QbConfig.Drive.WHEEL_BL_Y_M, -QbConfig.Drive.WHEEL_BR_Y_M, EPS);
        double mx = (QbConfig.Drive.WHEEL_FL_X_M + QbConfig.Drive.WHEEL_BL_X_M + QbConfig.Drive.WHEEL_FR_X_M
                + QbConfig.Drive.WHEEL_BR_X_M) / 4.0;
        assertEquals(mx, QbConfig.Drive.PATTERN_CENTER_X_M, EPS);
        assertEquals(0.0, QbConfig.Drive.PATTERN_CENTER_Y_M, EPS);
    }

    @Test
    public void i10PinpointOffsetsAreThePodPositions() {
        assertEquals(QbConfig.Odometry.POD_FORWARD_CENTER_Y_M, QbConfig.Odometry.X_POD_OFFSET_M, EPS);
        assertEquals(QbConfig.Odometry.POD_STRAFE_CENTER_X_M, QbConfig.Odometry.Y_POD_OFFSET_M, EPS);
    }

    private static Map<String, Double> doubles(Class<?> c) throws IllegalAccessException {
        Map<String, Double> out = new HashMap<>();
        for (Field f : c.getDeclaredFields()) {
            if (Modifier.isStatic(f.getModifiers()) && Modifier.isPublic(f.getModifiers())
                    && f.getType() == double.class) {
                out.put(f.getName(), f.getDouble(null));
            }
        }
        return out;
    }

    @Test
    public void i13UnitTwinsAgree() throws IllegalAccessException {
        int pairs = 0;
        for (Class<?> c : QbConfig.class.getDeclaredClasses()) {
            Map<String, Double> d = doubles(c);
            for (Map.Entry<String, Double> e : d.entrySet()) {
                String n = e.getKey();
                if (n.endsWith("_RAD_PER_S")) {
                    String base = n.substring(0, n.length() - "_RAD_PER_S".length());
                    Double rpm = d.get(base + "_RPM");
                    Double dps = d.get(base + "_DEG_PER_S");
                    assertTrue(c.getSimpleName() + "." + n + " has no twin", rpm != null || dps != null);
                    if (rpm != null) {
                        assertEquals(c.getSimpleName() + "." + n, rpm * 2.0 * Math.PI / 60.0, e.getValue(), 1e-9);
                    } else {
                        assertEquals(c.getSimpleName() + "." + n, Math.toRadians(dps), e.getValue(), 1e-12);
                    }
                    pairs++;
                } else if (n.endsWith("_RAD") && !n.startsWith("COUNTS_PER_")) {
                    Double deg = d.get(n.substring(0, n.length() - 4) + "_DEG");
                    assertTrue(c.getSimpleName() + "." + n + " has no _DEG twin", deg != null);
                    assertEquals(c.getSimpleName() + "." + n, Math.toRadians(deg), e.getValue(), 1e-12);
                    pairs++;
                } else if (n.endsWith("_MPS2")) {
                    Double g = d.get(n.substring(0, n.length() - 5) + "_G");
                    assertTrue(c.getSimpleName() + "." + n + " has no _G twin", g != null);
                    assertEquals(c.getSimpleName() + "." + n, g * 9.80665, e.getValue(), 1e-9);
                    pairs++;
                }
            }
        }
        assertEquals(QbConfig.Turret.COUNTS_PER_DEG * 180.0 / Math.PI, QbConfig.Turret.COUNTS_PER_RAD, 1e-9);
        assertTrue("found " + pairs + " twins", pairs > 30);
    }

    @Test
    public void i14MassIsUnderTheCapAfterApproval() {
        // APPROVAL level: the user set mass aside until the CAD approval (CONFIG-GEN.md 11.1).
        Assume.assumeTrue("mass waits for the CAD approval", QbConfig.Meta.CAD_APPROVED);
        assertTrue(QbConfig.Mass.TOTAL_KG <= QbConfig.Mass.CAP_KG);
    }

    @Test
    public void i15NoRetiredNamesInAnyGeneratedClass() {
        String[] retired = {"FLOWER_TOOL", "FLOWER_BOLT", "FLOWER_SWING", "SWING_RAKE"};
        for (Class<?> c : new Class<?>[] {QbConfig.class, Ports.class, ClearanceMap.class, FieldConfig.class}) {
            checkNoRetired(c, retired);
            for (Class<?> inner : c.getDeclaredClasses()) {
                checkNoRetired(inner, retired);
            }
        }
        for (int i = 0; i < Ports.COUNT; i++) {
            assertFalse(Ports.name(i), Ports.name(i).toLowerCase(Locale.ROOT).startsWith("flower"));
        }
    }

    private static void checkNoRetired(Class<?> c, String[] retired) {
        for (Field f : c.getDeclaredFields()) {
            for (String r : retired) {
                assertFalse(c.getSimpleName() + "." + f.getName(), f.getName().contains(r));
            }
        }
    }

    private static File projectRoot() {
        File d = new File(System.getProperty("user.dir")).getAbsoluteFile();
        while (d != null && !new File(d, "settings.gradle").isFile()) {
            d = d.getParentFile();
        }
        assertTrue("project root (settings.gradle) not found", d != null);
        return d;
    }

    @Test
    public void i16QbConfigStaysUnder3000Lines() throws IOException {
        File f = new File(projectRoot(),
                "TeamCode/src/main/java/org/firstinspires/ftc/teamcode/config/generated/QbConfig.java");
        List<String> lines = Files.readAllLines(f.toPath(), StandardCharsets.UTF_8);
        assertTrue(lines.size() + " lines", lines.size() < 3000);
    }

    @Test
    public void c12WallLensesSitOnTheMidlinesAndAimOutward() {
        assertEquals(0.0, QbConfig.WallSensors.FRONT_LENS_Y_M, EPS);
        assertEquals(0.0, QbConfig.WallSensors.REAR_LENS_Y_M, EPS);
        assertEquals(0.0, QbConfig.WallSensors.LEFT_LENS_X_M, EPS);
        assertEquals(0.0, QbConfig.WallSensors.RIGHT_LENS_X_M, EPS);
        assertEquals(1.0, QbConfig.WallSensors.FRONT_DIR_X, EPS);
        assertEquals(-1.0, QbConfig.WallSensors.REAR_DIR_X, EPS);
        assertEquals(1.0, QbConfig.WallSensors.LEFT_DIR_Y, EPS);
        assertEquals(-1.0, QbConfig.WallSensors.RIGHT_DIR_Y, EPS);
        assertEquals(QbConfig.Size.EXTENT_FRONT_M - QbConfig.WallSensors.FRONT_LENS_X_M,
                QbConfig.WallSensors.FRONT_INSET_M, 1e-9);
        assertEquals(QbConfig.Size.EXTENT_LEFT_M - QbConfig.WallSensors.LEFT_LENS_Y_M,
                QbConfig.WallSensors.LEFT_INSET_M, 1e-9);
    }

    @Test
    public void c13LimelightCodeLensUsesTheUsersFixedLateralOffset() {
        // Decision 8b: the code constant is the user's 100 mm; the CAD lens record (limelight.lens, 95.0 mm lateral) is
        // emitted as LENS_CAD so C13 checks the CAD's own lens, not a value computed from the body center (review m6).
        assertEquals(QbConfig.Limelight.BODY_OFFSET_DECISION_M, QbConfig.Limelight.LENS_Y_M, EPS);
        double cadLensY = QbConfig.Limelight.LENS_CAD_Y_M;
        assertEquals("C13: body center minus the CAD lens is the vendor lens offset (5.0 mm within 0.1 mm)",
                QbConfig.Limelight.LENS_LOCAL_Y_M, QbConfig.Limelight.BODY_CENTER_Y_M - cadLensY, 0.0001);
        assertEquals(0.005, QbConfig.Limelight.LENS_LOCAL_Y_M, 0.0001);
        assertEquals("same x as the CAD", QbConfig.Limelight.LENS_CAD_X_M, QbConfig.Limelight.LENS_X_M, 1e-9);
        assertEquals("same z as the CAD", QbConfig.Limelight.LENS_CAD_Z_M, QbConfig.Limelight.LENS_Z_M, 1e-9);
        assertTrue("C13 note: code lens differs from the CAD by at most 6 mm",
                Math.abs(QbConfig.Limelight.LENS_Y_M - cadLensY) <= 0.006);
    }

    @Test
    public void theShovelIsForFlowersOnlyNeverAFloorScoop() {
        assertTrue(QbConfig.Shovel.FLOWER_ONLY);
        for (ClearanceMap.Shovel s : ClearanceMap.Shovel.values()) {
            String n = s.name();
            assertFalse(n, n.contains("FLOOR") || n.contains("SCOOP") || n.contains("GROUND") || n.contains("PICK"));
        }
    }
}
