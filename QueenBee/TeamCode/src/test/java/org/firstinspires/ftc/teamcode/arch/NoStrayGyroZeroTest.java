package org.firstinspires.ftc.teamcode.arch;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

import org.firstinspires.ftc.teamcode.arch.SourceScan.JavaFile;
import org.junit.Test;

/**
 * LOCALIZATION.md 6.6.1 and 18.1, AUTO-SPIN.md 6.1 and 8, M1-PLAN.md G8, M3-PLAN.md 1.1 and G24: the gyro and position
 * zeros ({@code resetPosAndIMU}, {@code recalibrateIMU}) and the Pinpoint driver itself appear only in
 * {@code io/hardware/OdometryIOHardware}, which calls each zero exactly once (behind the request edge); no file names
 * Pedro's {@code PinpointLocalizer} (its INIT zero and sleep, AUTO-SPIN.md C1; so no {@code new PinpointLocalizer}) or
 * its builder; no file writes a Pinpoint position ({@code setPosX}, {@code setPosY}, a pose-shaped {@code setPosition}
 * anywhere, and nothing in the one driver file calls {@code setPosition} or {@code setHeading}); and each request flag is
 * set only by its owner: the zero flags by {@code GyroGuard}, the settings, read-back, and CRC flags by
 * {@code PinpointSetup} (plus {@code OdometryOutputs} itself and the replay world). A source scan; comments and strings
 * are blanked first.
 */
public class NoStrayGyroZeroTest {
    static final String ODOMETRY_HARDWARE = "io/hardware/OdometryIOHardware.java";

    /** Names that may appear only in {@link #ODOMETRY_HARDWARE}. */
    static final Pattern GYRO_ZERO = Pattern.compile("\\b(resetPosAndIMU|recalibrateIMU|GoBildaPinpointDriver)\\b");

    /** A zero call on the driver (counted in {@link #ODOMETRY_HARDWARE}: exactly one of each). */
    static final Pattern ZERO_CALL = Pattern.compile("\\.\\s*(resetPosAndIMU|recalibrateIMU)\\s*\\(");

    /** Names that may appear nowhere. */
    static final Pattern NEVER = Pattern.compile("\\b(PinpointLocalizer|pinpointLocalizer|PinpointConstants|setPosX|setPosY)\\b");

    /** A position write on the driver: allowed nowhere, also not in the one driver file. */
    static final Pattern POSITION_WRITE = Pattern.compile("\\b(setPosition|setHeading)\\s*\\(");

    /** A pose-shaped {@code setPosition} (a {@code Pose2D} or a pose argument), anywhere: never a servo's. */
    static final Pattern POSE_WRITE = Pattern.compile(
            "\\bsetPosition\\s*\\(\\s*(new\\s+Pose2D\\b|[A-Za-z_][\\w.]*[pP]ose\\w*\\s*[,)])");

    /** Setting a zero flag to anything but false. */
    static final Pattern ZERO_FLAG_SET = Pattern.compile(
            "\\b(requestResetPosAndImu|requestRecalibrateImu)\\s*=(?!=)(?!\\s*false\\b)");

    /** Setting a settings, read-back, or CRC flag to anything but false. */
    static final Pattern SETUP_FLAG_SET = Pattern.compile(
            "\\b(requestWriteSettings|requestReadback|requestCrc)\\s*=(?!=)(?!\\s*false\\b)");

    /** Files that may set the zero flags: the outputs (log read), GyroGuard, and the replay world. */
    static final List<String> ZERO_FLAG_OWNERS = Arrays.asList("io/OdometryOutputs.java", "localization/GyroGuard.java");

    /** Files that may set the setup flags: the outputs (log read), PinpointSetup, and the replay world. */
    static final List<String> SETUP_FLAG_OWNERS = Arrays.asList("io/OdometryOutputs.java",
            "localization/PinpointSetup.java");

    @Test
    public void theZerosLiveInOneFile() {
        List<String> bad = new ArrayList<>();
        for (JavaFile f : SourceScan.teamMainFiles()) {
            bad.addAll(violations(f));
        }
        if (!bad.isEmpty()) {
            fail("NoStrayGyroZero: " + bad.size() + " violation(s)\n  " + String.join("\n  ", bad));
        }
    }

    @Test
    public void theDriverFileCallsEachZeroExactlyOnce() {
        JavaFile driver = null;
        for (JavaFile f : SourceScan.teamMainFiles()) {
            if (f.rel.equals(ODOMETRY_HARDWARE)) {
                driver = f;
            }
        }
        assertTrue(ODOMETRY_HARDWARE + " exists", driver != null);
        assertEquals("resetPosAndIMU call sites", 1, calls(driver, "resetPosAndIMU"));
        assertEquals("recalibrateIMU call sites", 1, calls(driver, "recalibrateIMU"));
    }

    @Test
    public void theRequestOwnersSetTheirFlags() {
        // the owners exist and really set their flags (a rename would make the scan above pass on nothing)
        int gyro = 0;
        int setup = 0;
        for (JavaFile f : SourceScan.teamMainFiles()) {
            if (f.rel.equals("localization/GyroGuard.java")) {
                gyro = count(ZERO_FLAG_SET, f);
                assertEquals("GyroGuard never sets a setup flag", 0, count(SETUP_FLAG_SET, f));
            } else if (f.rel.equals("localization/PinpointSetup.java")) {
                setup = count(SETUP_FLAG_SET, f);
                assertEquals("PinpointSetup never zeros", 0, count(ZERO_FLAG_SET, f));
            }
        }
        assertEquals(2, gyro);
        assertEquals(3, setup);
    }

    static List<String> violations(JavaFile f) {
        List<String> bad = new ArrayList<>();
        boolean driverFile = f.rel.equals(ODOMETRY_HARDWARE);
        Matcher m = GYRO_ZERO.matcher(f.code);
        while (m.find()) {
            if (!driverFile) {
                bad.add(f.at(m.start()) + " names " + m.group(1) + " (only " + ODOMETRY_HARDWARE + " may)");
            }
        }
        m = NEVER.matcher(f.code);
        while (m.find()) {
            bad.add(f.at(m.start()) + " names " + m.group(1) + " (never: reset once, never write)");
        }
        if (driverFile) {
            m = POSITION_WRITE.matcher(f.code);
            while (m.find()) {
                bad.add(f.at(m.start()) + " calls " + m.group(1) + " on the Pinpoint (never write a position)");
            }
        } else {
            m = POSE_WRITE.matcher(f.code);
            while (m.find()) {
                bad.add(f.at(m.start()) + " writes a pose with setPosition (never write a position)");
            }
        }
        boolean replay = f.rel.startsWith("io/replay/");
        if (!replay && !ZERO_FLAG_OWNERS.contains(f.rel)) {
            m = ZERO_FLAG_SET.matcher(f.code);
            while (m.find()) {
                bad.add(f.at(m.start()) + " sets " + m.group(1) + " (only GyroGuard may)");
            }
        }
        if (!replay && !SETUP_FLAG_OWNERS.contains(f.rel)) {
            m = SETUP_FLAG_SET.matcher(f.code);
            while (m.find()) {
                bad.add(f.at(m.start()) + " sets " + m.group(1) + " (only PinpointSetup may)");
            }
        }
        return bad;
    }

    private static int calls(JavaFile f, String name) {
        int n = 0;
        Matcher m = ZERO_CALL.matcher(f.code);
        while (m.find()) {
            if (m.group(1).equals(name)) {
                n++;
            }
        }
        return n;
    }

    private static int count(Pattern p, JavaFile f) {
        int n = 0;
        Matcher m = p.matcher(f.code);
        while (m.find()) {
            n++;
        }
        return n;
    }

    @Test
    public void theScannerCatchesBadCode() {
        assertEquals(1, violations(file("localization/Bad.java", "pinpoint.resetPosAndIMU();")).size());
        assertEquals(1, violations(file("opmodes/Bad.java", "driver.recalibrateIMU();")).size());
        assertEquals(1, violations(file("drive/Bad.java", "new PinpointLocalizer(map, c);")).size());
        assertEquals(1, violations(file("drive/Bad.java", "b.pinpointLocalizer(c);")).size());
        assertEquals(1, violations(file("drive/Bad.java", "p.setPosX(0, MM);")).size());
        assertEquals(1, violations(file(ODOMETRY_HARDWARE, "p.setPosition(pose);")).size());
        assertEquals(1, violations(file("drive/Bad.java", "odo.setPosition(new Pose2D(MM, 0, 0, RAD, 0));")).size());
        assertEquals(1, violations(file("drive/Bad.java", "odo.setPosition(startPose);")).size());
        assertEquals(1, violations(file("teleop/Bad.java", "out.odometry.requestResetPosAndImu = true;")).size());
        assertEquals(1, violations(file("localization/PinpointSetup.java", "req.requestRecalibrateImu = true;")).size());
        assertEquals(1, violations(file("localization/GyroGuard.java", "req.requestWriteSettings = true;")).size());
        assertEquals(1, violations(file("localization/QbLocalizer.java", "req.requestReadback = pulse;")).size());
        assertEquals(1, violations(file("teleop/Bad.java", "o.requestCrc = true;")).size());
        assertEquals(0, violations(file("teleop/Ok.java", "out.odometry.requestResetPosAndImu = false;")).size());
        assertEquals(0, violations(file("teleop/Ok.java", "if (o.requestResetPosAndImu == true) { }")).size());
        assertEquals(0, violations(file("localization/GyroGuard.java", "out.requestResetPosAndImu = true;")).size());
        assertEquals(0, violations(file("localization/PinpointSetup.java", "req.requestCrc = pulseCrc;")).size());
        assertEquals(0, violations(file("io/replay/Ok.java", "o.requestReadback = r.getBool();")).size());
        assertEquals(0, violations(file(ODOMETRY_HARDWARE, "p.resetPosAndIMU();")).size());
        assertEquals(0, violations(file("subsystems/Ok.java", "hood.setPosition(0.4); // resetPosAndIMU")).size());
        assertEquals(0, violations(file("subsystems/Ok.java", "gate.setPosition(GATE_CLOSED);")).size());
        assertEquals(2, calls(file(ODOMETRY_HARDWARE, "p.resetPosAndIMU(); q.resetPosAndIMU ();"), "resetPosAndIMU"));
    }

    private static JavaFile file(String rel, String text) {
        return new JavaFile(rel, text);
    }
}
