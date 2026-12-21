package org.firstinspires.ftc.teamcode.arch;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;
import static org.junit.Assume.assumeTrue;

import java.io.File;
import java.io.IOException;
import java.math.BigInteger;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.security.MessageDigest;
import java.security.NoSuchAlgorithmException;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.stream.Collectors;
import java.util.stream.Stream;

import org.junit.Test;

/**
 * Guards the pinned Kinetic library copy in {@code TeamCode/src/main/java/com/kinetic} (KINETIC-PLAN.md 3.3, the
 * INTEGRATION.md 2.5 pattern). The copy is never edited; a re-pin re-runs INTEGRATION.md 2.4 steps 1 to 3 and
 * {@code python tools/kinetic/pin.py --write}, then raises {@link #ACKNOWLEDGED_KINETIC_VERSION} only after reading
 * Kinetic's change notes. Every pre-release says the same VERSION, so the digest in {@code kinetic.pin}, not VERSION,
 * is the pin's identity.
 */
public class KineticManifestTest {
    /** Raise only after reading the Kinetic change notes for the new pin. */
    static final String ACKNOWLEDGED_KINETIC_VERSION = "1.9.10";

    private static final String COPY = "TeamCode/src/main/java/com/kinetic";
    private static final String HEX40 = "[0-9a-f]{40}";

    /** The Android project root (QueenBee/): unit tests run from TeamCode/, so walk up to settings.gradle. */
    private static File projectRoot() {
        File d = new File(System.getProperty("user.dir")).getAbsoluteFile();
        while (d != null && !new File(d, "settings.gradle").isFile()) {
            d = d.getParentFile();
        }
        assertNotNull("project root (settings.gradle) not found above " + System.getProperty("user.dir"), d);
        return d;
    }

    private static List<String> pinLines(File pin) throws IOException {
        assertTrue(pin + " is missing: run the INTEGRATION.md 2.4 copy steps and tools/kinetic/pin.py --write",
                pin.isFile());
        String text = new String(Files.readAllBytes(pin.toPath()), StandardCharsets.UTF_8).replace("\r", "");
        List<String> lines = new ArrayList<>();
        for (String line : text.split("\n")) {
            if (!line.isEmpty()) {
                lines.add(line);
            }
        }
        return lines;
    }

    private static String pinValue(List<String> lines, String key) {
        for (String line : lines) {
            if (line.startsWith(key + "=")) {
                return line.substring(key.length() + 1).trim();
            }
        }
        return null;
    }

    /** SHA-256 over the sorted relative paths and CR-stripped contents; tools/kinetic/pin.py computes the same. */
    static String copyDigest(final Path root) throws IOException, NoSuchAlgorithmException {
        List<Path> files;
        try (Stream<Path> s = Files.walk(root)) {
            files = s.filter(Files::isRegularFile).collect(Collectors.toList());
        }
        // Sort by the normalized relative path: Path.compareTo ignores case on Windows but not on Linux CI.
        List<String[]> entries = new ArrayList<>();
        for (Path f : files) {
            entries.add(new String[] {root.relativize(f).toString().replace('\\', '/'), f.toString()});
        }
        Collections.sort(entries, (a, b) -> a[0].compareTo(b[0]));
        MessageDigest md = MessageDigest.getInstance("SHA-256");
        for (String[] e : entries) {
            md.update(e[0].getBytes(StandardCharsets.UTF_8));
            String text = new String(Files.readAllBytes(new File(e[1]).toPath()), StandardCharsets.UTF_8);
            md.update(text.replace("\r", "").getBytes(StandardCharsets.UTF_8));
        }
        return String.format("%064x", new BigInteger(1, md.digest()));
    }

    @Test
    public void versionAcknowledged() {
        assertEquals("Kinetic VERSION changed: read Kinetic's change notes, then raise ACKNOWLEDGED_KINETIC_VERSION",
                ACKNOWLEDGED_KINETIC_VERSION, com.kinetic.core.KineticCore.VERSION);
    }

    @Test
    public void copyMatchesPin() throws Exception {
        File root = projectRoot();
        File copy = new File(root, COPY);
        assertTrue(COPY + " is missing", copy.isDirectory());
        String expected = pinValue(pinLines(new File(root, "kinetic.pin")), "sha256");
        String actual = copyDigest(copy.toPath());
        assertEquals("Kinetic copy changed (sha256=" + actual + "): never edit com/kinetic; re-pin with INTEGRATION.md 2.4"
                + " and tools/kinetic/pin.py --write, or revert", expected, actual);
    }

    @Test
    public void pinFileShape() throws IOException {
        List<String> lines = pinLines(new File(projectRoot(), "kinetic.pin"));
        String commit = pinValue(lines, "commit");
        String tree = pinValue(lines, "tree");
        String sha = pinValue(lines, "sha256");
        assertTrue("kinetic.pin commit= must be 40 hex characters: " + commit, commit != null && commit.matches(HEX40));
        assertTrue("kinetic.pin tree= must be 40 hex characters: " + tree, tree != null && tree.matches(HEX40));
        assertTrue("kinetic.pin sha256= must be 64 hex characters: " + sha, sha != null && sha.matches("[0-9a-f]{64}"));
        assertTrue("kinetic.pin needs the line VERSION = \"" + com.kinetic.core.KineticCore.VERSION + "\"",
                lines.contains("VERSION = \"" + com.kinetic.core.KineticCore.VERSION + "\""));
        assertEquals("kinetic.pin holds commit=, tree=, the VERSION line, and sha256= only", 4, lines.size());
    }

    @Test
    public void fieldLabPinMatches() throws IOException {
        File fieldLabPin = new File(projectRoot().getParentFile(), "FieldLab/kinetic.pin");
        assumeTrue("FieldLab does not exist yet (M2)", fieldLabPin.isFile());
        assertEquals("FieldLab/kinetic.pin must equal QueenBee/kinetic.pin",
                pinLines(new File(projectRoot(), "kinetic.pin")), pinLines(fieldLabPin));
    }
}
