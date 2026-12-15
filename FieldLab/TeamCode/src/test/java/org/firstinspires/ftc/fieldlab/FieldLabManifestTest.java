package org.firstinspires.ftc.fieldlab;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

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

/**
 * FieldLab's Kinetic copy is the pinned copy, byte for byte (M2-PLAN.md 4.1): its digest equals {@code sha256=} in
 * {@code FieldLab/kinetic.pin}, and that file equals {@code QueenBee/kinetic.pin} when both are present. Fix a failure
 * with {@code python tools/kinetic/pin.py --copy-fieldlab}, never by hand.
 */
public class FieldLabManifestTest {
    private static final String COPY = "TeamCode/src/main/java/com/kinetic";

    /** The FieldLab Gradle root: unit tests run from TeamCode/, so walk up to settings.gradle. */
    static File projectRoot() {
        File d = new File(System.getProperty("user.dir")).getAbsoluteFile();
        while (d != null && !new File(d, "settings.gradle").isFile()) {
            d = d.getParentFile();
        }
        assertNotNull("FieldLab root (settings.gradle) not found above " + System.getProperty("user.dir"), d);
        return d;
    }

    private static String pinText(File pin) throws IOException {
        assertTrue(pin + " is missing: run python tools/kinetic/pin.py --copy-fieldlab", pin.isFile());
        return new String(Files.readAllBytes(pin.toPath()), StandardCharsets.UTF_8).replace("\r", "").trim();
    }

    private static String pinValue(String text, String key) {
        for (String line : text.split("\n")) {
            if (line.startsWith(key + "=")) {
                return line.substring(key.length() + 1).trim();
            }
        }
        return null;
    }

    /** SHA-256 over the sorted relative paths and CR-stripped contents; tools/kinetic/pin.py computes the same. */
    static String copyDigest(Path root) throws IOException, NoSuchAlgorithmException {
        List<Path> files;
        try (Stream<Path> s = Files.walk(root)) {
            files = s.filter(Files::isRegularFile).collect(Collectors.toList());
        }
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
    public void copyDigestEqualsThePin() throws Exception {
        File root = projectRoot();
        File copy = new File(root, COPY);
        assertTrue(copy + " is missing: run python tools/kinetic/pin.py --copy-fieldlab", copy.isDirectory());
        String expected = pinValue(pinText(new File(root, "kinetic.pin")), "sha256");
        assertNotNull("FieldLab/kinetic.pin has no sha256= line", expected);
        assertEquals("FieldLab's Kinetic copy differs from its pin: run python tools/kinetic/pin.py --copy-fieldlab",
                expected, copyDigest(copy.toPath()));
    }

    @Test
    public void pinEqualsQueenBeePin() throws Exception {
        File queenBee = new File(projectRoot().getParentFile(), "QueenBee/kinetic.pin");
        if (!queenBee.isFile()) {
            return; // FieldLab built on its own
        }
        assertEquals("FieldLab/kinetic.pin must equal QueenBee/kinetic.pin", pinText(queenBee),
                pinText(new File(projectRoot(), "kinetic.pin")));
    }
}
