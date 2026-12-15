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

    /**
     * True when the run asked to rewrite this golden file ({@code -PupdateGolden=<name>}, TEST-PLAN.md 4.22). Refused
     * (an {@link IllegalStateException}) while a local field or model override is set ({@link #localOverride}), so a
     * committed golden is always made from the public, manual-value field (SIM-3D-DESIGN 10.6).
     */
    public static boolean updateGolden(String name) {
        if (!name.equals(System.getProperty("qb.updateGolden", ""))) {
            return false;
        }
        String local = localOverride();
        if (local != null) {
            throw new IllegalStateException("-PupdateGolden=" + name + " refused: the local override " + local
                    + " is set, and a committed golden must use the public field values only; rerun without it");
        }
        return true;
    }

    /** The local field or model overrides a committed artifact must not be made with (SIM-3D-DESIGN 10.6). */
    public static final String[] LOCAL_OVERRIDE_PROPERTIES = {"qb.fieldCad", "qb.robotModel", "qb.hiveHalfSwingDeg",
            "qb.ascopeCenterM"};

    /** The first local override that is set ({@code -D<property>} or the {@code QB_FIELD_CAD} variable), or null. */
    public static String localOverride() {
        for (String p : LOCAL_OVERRIDE_PROPERTIES) {
            if (!System.getProperty(p, "").trim().isEmpty()) {
                return "-D" + p;
            }
        }
        String env = System.getenv("QB_FIELD_CAD");
        return env != null && !env.trim().isEmpty() ? "QB_FIELD_CAD" : null;
    }
}
