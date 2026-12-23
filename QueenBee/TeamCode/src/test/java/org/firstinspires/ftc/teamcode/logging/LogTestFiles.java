package org.firstinspires.ftc.teamcode.logging;

import static org.junit.Assert.assertNotNull;

import java.io.File;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;

/** Test resources, and the guard on rewriting committed golden files. */
public final class LogTestFiles {
    private LogTestFiles() {
    }

    /** The folder holding settings.gradle. */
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
        return Files.readAllBytes(f.toPath());
    }

    public static String readText(File f) throws IOException {
        return new String(readBytes(f), StandardCharsets.UTF_8);
    }

    /**
     * True when the run asked to rewrite this golden file. Throws while a local override is set, so a committed golden
     * always uses the public field values.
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

    public static final String[] LOCAL_OVERRIDE_PROPERTIES = {"qb.fieldCad", "qb.robotModel", "qb.hiveHalfSwingDeg",
            "qb.ascopeCenterM"};

    /** The first local field or model override that is set, or null. */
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
