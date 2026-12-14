package org.firstinspires.ftc.teamcode.arch;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.fail;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

import org.firstinspires.ftc.teamcode.arch.SourceScan.JavaFile;
import org.junit.Test;

/**
 * LOCALIZATION.md 6.6.1 and 18.1, AUTO-SPIN.md 6.1 and 8, M1-PLAN.md G8: the gyro and position zeros
 * ({@code resetPosAndIMU}, {@code recalibrateIMU}) and the Pinpoint driver itself appear only in
 * {@code io/hardware/OdometryIOHardware}; no file names Pedro's {@code PinpointLocalizer} (its INIT zero and sleep,
 * AUTO-SPIN.md C1) or its builder; no file writes a Pinpoint position ({@code setPosX}, {@code setPosY}, and nothing in
 * the one driver file calls {@code setPosition} or {@code setHeading}); and the two request flags are set only by their
 * owners. A source scan; comments and strings are blanked first.
 */
public class NoStrayGyroZeroTest {
    static final String ODOMETRY_HARDWARE = "io/hardware/OdometryIOHardware.java";

    /** Names that may appear only in {@link #ODOMETRY_HARDWARE}. */
    static final Pattern GYRO_ZERO = Pattern.compile("\\b(resetPosAndIMU|recalibrateIMU|GoBildaPinpointDriver)\\b");

    /** Names that may appear nowhere. */
    static final Pattern NEVER = Pattern.compile("\\b(PinpointLocalizer|pinpointLocalizer|PinpointConstants|setPosX|setPosY)\\b");

    /** A position write on the driver: allowed nowhere, also not in the one driver file. */
    static final Pattern POSITION_WRITE = Pattern.compile("\\b(setPosition|setHeading)\\s*\\(");

    /** Setting a request flag to anything but false. */
    static final Pattern REQUEST_SET = Pattern.compile(
            "\\b(requestResetPosAndImu|requestRecalibrateImu)\\s*=(?!=)(?!\\s*false\\b)");

    /** Files that may set the request flags: the outputs (log read), the M3 owners, and the replay world. */
    static final List<String> REQUEST_OWNERS = Arrays.asList(
            "io/OdometryOutputs.java", "localization/GyroGuard.java", "localization/PinpointSetup.java");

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
        }
        boolean owner = REQUEST_OWNERS.contains(f.rel) || f.rel.startsWith("io/replay/");
        if (!owner) {
            m = REQUEST_SET.matcher(f.code);
            while (m.find()) {
                bad.add(f.at(m.start()) + " sets " + m.group(1) + " (only GyroGuard and PinpointSetup may)");
            }
        }
        return bad;
    }

    @Test
    public void theScannerCatchesBadCode() {
        assertEquals(1, violations(file("localization/Bad.java", "pinpoint.resetPosAndIMU();")).size());
        assertEquals(1, violations(file("opmodes/Bad.java", "driver.recalibrateIMU();")).size());
        assertEquals(1, violations(file("drive/Bad.java", "new PinpointLocalizer(map, c);")).size());
        assertEquals(1, violations(file("drive/Bad.java", "b.pinpointLocalizer(c);")).size());
        assertEquals(1, violations(file("drive/Bad.java", "p.setPosX(0, MM);")).size());
        assertEquals(1, violations(file(ODOMETRY_HARDWARE, "p.setPosition(pose);")).size());
        assertEquals(1, violations(file("teleop/Bad.java", "out.odometry.requestResetPosAndImu = true;")).size());
        assertEquals(0, violations(file("teleop/Ok.java", "out.odometry.requestResetPosAndImu = false;")).size());
        assertEquals(0, violations(file("teleop/Ok.java", "if (o.requestResetPosAndImu == true) { }")).size());
        assertEquals(0, violations(file("localization/GyroGuard.java", "out.requestResetPosAndImu = true;")).size());
        assertEquals(0, violations(file(ODOMETRY_HARDWARE, "p.resetPosAndIMU();")).size());
        assertEquals(0, violations(file("subsystems/Ok.java", "hood.setPosition(0.4); // resetPosAndIMU")).size());
    }

    private static JavaFile file(String rel, String text) {
        return new JavaFile(rel, text);
    }
}
