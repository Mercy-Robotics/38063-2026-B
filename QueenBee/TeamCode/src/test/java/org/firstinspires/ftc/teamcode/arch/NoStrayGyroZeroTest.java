package org.firstinspires.ftc.teamcode.arch;

import static org.firstinspires.ftc.teamcode.arch.SourceScan.assertCaught;
import static org.firstinspires.ftc.teamcode.arch.SourceScan.assertClean;
import static org.firstinspires.ftc.teamcode.arch.SourceScan.assertPasses;
import static org.firstinspires.ftc.teamcode.arch.SourceScan.matches;
import static org.junit.Assert.assertEquals;

import java.util.List;
import java.util.regex.Pattern;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.arch.SourceScan.JavaFile;

/**
 * The Pinpoint is zeroed once and never position-written: only {@code OdometryIOHardware} names its driver and calls each
 * zero, at one place each; no one names Pedro's own Pinpoint localizer (it zeros and sleeps in INIT) or writes a position;
 * and only {@code GyroGuard} and {@code PinpointSetup} raise the request flags.
 */
public class NoStrayGyroZeroTest {
    private static final String DRIVER_FILE = "io/hardware/OdometryIOHardware.java";
    private static final String OUTPUTS = "io/OdometryOutputs.java";
    private static final String GUARD = "localization/GyroGuard.java";
    private static final String SETUP = "localization/PinpointSetup.java";

    private static final Pattern DRIVER = Pattern.compile("\\b(resetPosAndIMU|recalibrateIMU|GoBildaPinpointDriver)\\b");
    private static final Pattern NEVER = Pattern.compile(
            "\\b(PinpointLocalizer|pinpointLocalizer|PinpointConstants|setPosX|setPosY)\\b");
    private static final Pattern POSITION_WRITE = Pattern.compile("\\b(setPosition|setHeading)\\s*\\(");
    /** A pose argument: never a servo's {@code setPosition}. */
    private static final Pattern POSE_WRITE = Pattern.compile(
            "\\bsetPosition\\s*\\(\\s*(new\\s+Pose2D\\b|[A-Za-z_][\\w.]*[pP]ose\\w*\\s*[,)])");
    private static final String NOT_FALSE = "\\s*=(?!=)(?!\\s*false\\b)";
    private static final Pattern ZERO_FLAG = Pattern.compile("\\b(requestResetPosAndImu|requestRecalibrateImu)" + NOT_FALSE);
    private static final Pattern SETUP_FLAG = Pattern.compile(
            "\\b(requestWriteSettings|requestReadback|requestCrc)" + NOT_FALSE);

    @Test
    public void theZerosLiveInOneFile() {
        assertClean(NoStrayGyroZeroTest::violations);
    }

    @Test
    public void theDriverFileCallsEachZeroExactlyOnce() {
        JavaFile driver = SourceScan.mainFile(DRIVER_FILE);
        for (String zero : new String[] {"resetPosAndIMU", "recalibrateIMU"}) {
            assertEquals(zero, 1, count(driver, Pattern.compile("\\.\\s*" + zero + "\\s*\\(")));
        }
    }

    /** A renamed flag would make the scan pass on nothing. */
    @Test
    public void theRequestOwnersSetTheirFlags() {
        assertEquals(2, count(SourceScan.mainFile(GUARD), ZERO_FLAG));
        assertEquals(3, count(SourceScan.mainFile(SETUP), SETUP_FLAG));
    }

    @Test
    public void theScannerCatchesBadCode() {
        assertCaught(NoStrayGyroZeroTest::violations, "drive/Bad.java", "pinpoint.resetPosAndIMU();",
                "driver.recalibrateIMU();", "new PinpointLocalizer(map, c);", "b.pinpointLocalizer(c);",
                "p.setPosX(0, MM);", "odo.setPosition(new Pose2D(MM, 0, 0, RAD, 0));", "odo.setPosition(startPose);",
                "out.odometry.requestResetPosAndImu = true;", "req.requestReadback = pulse;", "o.requestCrc = true;");
        assertCaught(NoStrayGyroZeroTest::violations, DRIVER_FILE, "p.setPosition(pose);");
        assertCaught(NoStrayGyroZeroTest::violations, SETUP, "req.requestRecalibrateImu = true;");
        assertCaught(NoStrayGyroZeroTest::violations, GUARD, "req.requestWriteSettings = true;");
        assertPasses(NoStrayGyroZeroTest::violations, "subsystems/Ok.java", "o.requestResetPosAndImu = false;",
                "if (o.requestResetPosAndImu == true) { }", "hood.setPosition(0.4); // resetPosAndIMU",
                "gate.setPosition(GATE_CLOSED);");
        assertPasses(NoStrayGyroZeroTest::violations, GUARD, "out.requestResetPosAndImu = true;");
        assertPasses(NoStrayGyroZeroTest::violations, SETUP, "req.requestCrc = pulseCrc;");
        assertPasses(NoStrayGyroZeroTest::violations, DRIVER_FILE, "p.resetPosAndIMU();");
    }

    private static List<String> violations(JavaFile f) {
        List<String> bad = matches(f, f.code, NEVER, "(never: reset once, never write)");
        if (f.rel.equals(DRIVER_FILE)) {
            bad.addAll(matches(f, f.code, POSITION_WRITE, "on the Pinpoint (never write a position)"));
        } else {
            bad.addAll(matches(f, f.code, DRIVER, "(only " + DRIVER_FILE + " may)"));
            bad.addAll(matches(f, f.code, POSE_WRITE, "(never write a position)"));
        }
        boolean copiesFlags = f.rel.equals(OUTPUTS) || f.pkg.equals("io/replay");
        if (!copiesFlags && !f.rel.equals(GUARD)) {
            bad.addAll(matches(f, f.code, ZERO_FLAG, "(only GyroGuard may)"));
        }
        if (!copiesFlags && !f.rel.equals(SETUP)) {
            bad.addAll(matches(f, f.code, SETUP_FLAG, "(only PinpointSetup may)"));
        }
        return bad;
    }

    private static int count(JavaFile f, Pattern p) {
        return matches(f, f.code, p, "").size();
    }
}
