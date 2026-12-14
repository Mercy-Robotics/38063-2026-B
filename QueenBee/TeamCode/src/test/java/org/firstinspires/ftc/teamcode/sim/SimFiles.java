package org.firstinspires.ftc.teamcode.sim;

import java.io.File;
import java.io.IOException;
import java.io.UncheckedIOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.stream.Collectors;
import java.util.stream.Stream;

/** Source and resource paths for the sim tests (the same roots {@code arch/SourceScan} uses). */
public final class SimFiles {
    private SimFiles() {
    }

    /** The Android project root ({@code QueenBee/}, the folder with {@code settings.gradle}). */
    public static File projectRoot() {
        File d = new File(System.getProperty("user.dir")).getAbsoluteFile();
        while (d != null && !new File(d, "settings.gradle").isFile()) {
            d = d.getParentFile();
        }
        if (d == null) {
            throw new IllegalStateException("settings.gradle not found above " + System.getProperty("user.dir"));
        }
        return d;
    }

    /** {@code TeamCode/src/main/java/org/firstinspires/ftc/teamcode}. */
    public static File teamMainDir() {
        return new File(projectRoot(), "TeamCode/src/main/java/org/firstinspires/ftc/teamcode");
    }

    /** {@code TeamCode/src/test/resources}. */
    public static File testResources() {
        return new File(projectRoot(), "TeamCode/src/test/resources");
    }

    /** A file's text with {@code \r} removed. */
    public static String read(File f) {
        try {
            return new String(Files.readAllBytes(f.toPath()), StandardCharsets.UTF_8).replace("\r", "");
        } catch (IOException e) {
            throw new UncheckedIOException(e);
        }
    }

    /** Every {@code .java} file under {@code dir}, sorted. */
    public static List<File> javaFiles(File dir) {
        if (!dir.isDirectory()) {
            return new ArrayList<>();
        }
        try (Stream<Path> s = Files.walk(dir.toPath())) {
            return s.filter(p -> p.toString().endsWith(".java")).map(Path::toFile).sorted()
                    .collect(Collectors.toList());
        } catch (IOException e) {
            throw new UncheckedIOException(e);
        }
    }

    /** Source with block and line comments blanked (string literals kept). */
    public static String code(String src) {
        return src.replaceAll("(?s)/\\*.*?\\*/", " ").replaceAll("//[^\\n]*", " ");
    }
}
