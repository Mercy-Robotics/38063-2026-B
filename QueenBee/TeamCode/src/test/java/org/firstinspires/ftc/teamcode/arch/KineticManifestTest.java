package org.firstinspires.ftc.teamcode.arch;

import static org.junit.Assert.assertEquals;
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
import java.util.List;
import java.util.Map;
import java.util.TreeMap;
import java.util.stream.Stream;

import org.junit.Test;

/**
 * The pinned Kinetic copy is never edited. To re-pin: copy it, run {@code python tools/kinetic/pin.py --write}, read Kinetic's
 * change notes, then raise {@link #ACKNOWLEDGED_KINETIC_VERSION}. Pre-releases share one VERSION, so the digest in
 * {@code kinetic.pin} is the pin's identity.
 */
public class KineticManifestTest {
    static final String ACKNOWLEDGED_KINETIC_VERSION = "1.9.16";

    private static final String COPY = "TeamCode/src/main/java/com/kinetic";
    private static final String HEX40 = "[0-9a-f]{40}";

    private static List<String> pinLines(File pin) throws IOException {
        assertTrue(pin + " is missing: run the Kinetic copy steps and tools/kinetic/pin.py --write",
                pin.isFile());
        List<String> lines = new ArrayList<>();
        for (String line : SourceScan.read(pin.toPath()).split("\n")) {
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
        // Sorted by the normalized relative path: Path.compareTo ignores case on Windows but not on Linux CI.
        TreeMap<String, Path> files = new TreeMap<>();
        try (Stream<Path> s = Files.walk(root)) {
            s.filter(Files::isRegularFile).forEach(f -> files.put(root.relativize(f).toString().replace('\\', '/'), f));
        }
        MessageDigest md = MessageDigest.getInstance("SHA-256");
        for (Map.Entry<String, Path> e : files.entrySet()) {
            md.update(e.getKey().getBytes(StandardCharsets.UTF_8));
            md.update(SourceScan.read(e.getValue()).getBytes(StandardCharsets.UTF_8));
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
        File root = SourceScan.projectRoot();
        File copy = new File(root, COPY);
        assertTrue(COPY + " is missing", copy.isDirectory());
        String expected = pinValue(pinLines(new File(root, "kinetic.pin")), "sha256");
        String actual = copyDigest(copy.toPath());
        assertEquals("Kinetic copy changed (sha256=" + actual + "): never edit com/kinetic; re-pin with"
                + " tools/kinetic/pin.py --write, or revert", expected, actual);
    }

    @Test
    public void pinFileShape() throws IOException {
        List<String> lines = pinLines(new File(SourceScan.projectRoot(), "kinetic.pin"));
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
        File fieldLabPin = new File(SourceScan.projectRoot().getParentFile(), "FieldLab/kinetic.pin");
        assumeTrue("no FieldLab", fieldLabPin.isFile());
        assertEquals("FieldLab/kinetic.pin must equal QueenBee/kinetic.pin",
                pinLines(new File(SourceScan.projectRoot(), "kinetic.pin")), pinLines(fieldLabPin));
    }
}
