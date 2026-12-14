package org.firstinspires.ftc.teamcode.logging;

import static org.junit.Assert.assertNotNull;

import java.io.ByteArrayOutputStream;
import java.io.File;
import java.io.FileInputStream;
import java.io.IOException;
import java.io.InputStream;
import java.nio.charset.StandardCharsets;

/** Test files of the logging and replay tests: the Android project root and the test resources folder. */
public final class LogTestFiles {
    private LogTestFiles() {
    }

    /** The Android project folder (the one holding settings.gradle). */
    public static File projectRoot() {
        File d = new File(System.getProperty("user.dir")).getAbsoluteFile();
        while (d != null && !new File(d, "settings.gradle").isFile()) {
            d = d.getParentFile();
        }
        assertNotNull("project root (settings.gradle) not found above " + System.getProperty("user.dir"), d);
        return d;
    }

    /** {@code TeamCode/src/test/resources/<rel>}. */
    public static File resource(String rel) {
        return new File(projectRoot(), "TeamCode/src/test/resources/" + rel);
    }

    public static byte[] readBytes(File f) throws IOException {
        try (InputStream in = new FileInputStream(f)) {
            ByteArrayOutputStream out = new ByteArrayOutputStream();
            byte[] b = new byte[8192];
            int n;
            while ((n = in.read(b)) > 0) {
                out.write(b, 0, n);
            }
            return out.toByteArray();
        }
    }

    public static String readText(File f) throws IOException {
        return new String(readBytes(f), StandardCharsets.UTF_8);
    }

    /** True when the run asked to rewrite this golden file ({@code -PupdateGolden=<name>}, TEST-PLAN.md 4.22). */
    public static boolean updateGolden(String name) {
        return name.equals(System.getProperty("qb.updateGolden", ""));
    }
}
