package org.firstinspires.ftc.teamcode.arch;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import java.lang.reflect.Field;
import java.nio.file.Files;
import java.util.Set;
import java.util.TreeSet;
import java.util.regex.Matcher;
import java.util.regex.Pattern;
import java.util.stream.Collectors;
import java.util.stream.Stream;

import com.kinetic.KineticTunable;

import org.firstinspires.ftc.teamcode.config.QbTuning;
import org.junit.Test;

/** No dead tunables, and no misspelled names: a name with no slot silently keeps its code default. */
public class LiveTuningTest {
    /** Read only when the follower is built, so an edit applies at the next INIT. */
    private static final String AT_INIT = "QbTuning\\.(DrivePath\\.\\w+)";

    @Test
    public void everyTunableIsReadAndEveryNameExists() throws Exception {
        Set<String> tunables = new TreeSet<>();
        Set<String> groups = new TreeSet<>();
        for (Class<?> c : QbTuning.class.getDeclaredClasses()) {
            for (Field f : c.getDeclaredFields()) {
                if (f.isAnnotationPresent(KineticTunable.class)) {
                    tunables.add(c.getSimpleName() + "." + f.getName());
                    groups.add(c.getSimpleName());
                }
            }
        }
        assertTrue(tunables.size() >= 55);
        Pattern name = Pattern.compile("\"((?:" + String.join("|", groups) + ")\\.[A-Z][A-Z0-9_]*)\"|" + AT_INIT);
        Set<String> read = new TreeSet<>();
        try (Stream<java.nio.file.Path> s = Files.walk(SourceScan.teamMainDir().toPath())) {
            for (java.nio.file.Path p : s.filter(x -> x.toString().endsWith(".java")).collect(Collectors.toList())) {
                Matcher m = name.matcher(SourceScan.read(p));
                while (m.find()) {
                    read.add(m.group(1) != null ? m.group(1) : m.group(2));
                }
            }
        }
        assertEquals(tunables, read);
    }
}
