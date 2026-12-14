package org.firstinspires.ftc.teamcode.arch;

import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;

import java.io.File;
import java.io.IOException;
import java.io.UncheckedIOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.regex.Matcher;
import java.util.regex.Pattern;
import java.util.stream.Collectors;
import java.util.stream.Stream;

/**
 * Source-scan helpers for the {@code arch} tests (no extra library). Unit tests run with {@code TeamCode/} as the working
 * directory, so the Android project root is found by walking up to {@code settings.gradle}, and the repo root (with
 * {@code docs/design/}) is its parent.
 */
final class SourceScan {
    static final String ROOT_PACKAGE = "org.firstinspires.ftc.teamcode";
    private static final Pattern IMPORT = Pattern.compile("(?m)^\\s*import\\s+(static\\s+)?([\\w.]+(?:\\.\\*)?)\\s*;");

    private SourceScan() {
    }

    /** One Java source file of the team code (never the pinned {@code com/kinetic} copy). */
    static final class JavaFile {
        /** Path under {@code org/firstinspires/ftc/teamcode/}, with '/', for example {@code shot/AimSolver.java}. */
        final String rel;
        /** Package path under the root package, for example {@code shot} or {@code config/generated}; "" for the root. */
        final String pkg;
        /** Simple class name (the file name without {@code .java}). */
        final String name;
        /** The file text with CR removed. */
        final String text;
        /** The text with comments and string and char literals blanked; newlines kept, so line numbers still match. */
        final String code;

        JavaFile(String rel, String text) {
            this.rel = rel;
            int slash = rel.lastIndexOf('/');
            this.pkg = slash < 0 ? "" : rel.substring(0, slash);
            this.name = rel.substring(slash + 1, rel.length() - ".java".length());
            this.text = text;
            this.code = stripCommentsAndStrings(text);
        }

        /** Fully qualified class name of the file's top-level class. */
        String className() {
            return ROOT_PACKAGE + "." + (pkg.isEmpty() ? "" : pkg.replace('/', '.') + ".") + name;
        }

        /** Imported names (static imports included), in file order. */
        List<String> imports() {
            List<String> out = new ArrayList<>();
            Matcher m = IMPORT.matcher(code);
            while (m.find()) {
                out.add(m.group(2));
            }
            return out;
        }

        /** 1-based line number of a character index. */
        int lineOf(int index) {
            int line = 1;
            for (int i = 0; i < index && i < text.length(); i++) {
                if (text.charAt(i) == '\n') {
                    line++;
                }
            }
            return line;
        }

        /** "rel:line" for a failure message. */
        String at(int index) {
            return rel + ":" + lineOf(index);
        }
    }

    /** The Android project root, {@code QueenBee/}. */
    static File projectRoot() {
        File d = new File(System.getProperty("user.dir")).getAbsoluteFile();
        while (d != null && !new File(d, "settings.gradle").isFile()) {
            d = d.getParentFile();
        }
        assertNotNull("project root (settings.gradle) not found above " + System.getProperty("user.dir"), d);
        return d;
    }

    /** The git repo root ({@code code/}), the folder that holds {@code docs/design/}. */
    static File repoRoot() {
        File r = projectRoot().getParentFile();
        assertTrue("repo root with docs/design not found above " + projectRoot(),
                r != null && new File(r, "docs/design").isDirectory());
        return r;
    }

    /** {@code TeamCode/src/main/java/org/firstinspires/ftc/teamcode}. */
    static File teamMainDir() {
        return new File(projectRoot(), "TeamCode/src/main/java/" + ROOT_PACKAGE.replace('.', '/'));
    }

    /** {@code TeamCode/src/test/java/org/firstinspires/ftc/teamcode}. */
    static File teamTestDir() {
        return new File(projectRoot(), "TeamCode/src/test/java/" + ROOT_PACKAGE.replace('.', '/'));
    }

    /** Every team main source file, sorted by path. */
    static List<JavaFile> teamMainFiles() {
        return javaFiles(teamMainDir());
    }

    static List<JavaFile> javaFiles(File dir) {
        if (!dir.isDirectory()) {
            return Collections.emptyList();
        }
        Path root = dir.toPath();
        List<Path> paths;
        try (Stream<Path> s = Files.walk(root)) {
            paths = s.filter(p -> p.toString().endsWith(".java") && Files.isRegularFile(p)).collect(Collectors.toList());
        } catch (IOException e) {
            throw new UncheckedIOException(e);
        }
        List<JavaFile> out = new ArrayList<>();
        for (Path p : paths) {
            out.add(new JavaFile(root.relativize(p).toString().replace('\\', '/'), read(p)));
        }
        out.sort((a, b) -> a.rel.compareTo(b.rel));
        return out;
    }

    static String read(Path p) {
        try {
            return new String(Files.readAllBytes(p), StandardCharsets.UTF_8).replace("\r", "");
        } catch (IOException e) {
            throw new UncheckedIOException(e);
        }
    }

    /** Blanks comments and string, text-block, and char literals; keeps every newline. */
    static String stripCommentsAndStrings(String s) {
        StringBuilder out = new StringBuilder(s.length());
        int i = 0;
        int n = s.length();
        while (i < n) {
            char c = s.charAt(i);
            if (c == '/' && i + 1 < n && s.charAt(i + 1) == '/') {
                while (i < n && s.charAt(i) != '\n') {
                    out.append(' ');
                    i++;
                }
            } else if (c == '/' && i + 1 < n && s.charAt(i + 1) == '*') {
                out.append("  ");
                i += 2;
                while (i < n && !(s.charAt(i) == '*' && i + 1 < n && s.charAt(i + 1) == '/')) {
                    out.append(s.charAt(i) == '\n' ? '\n' : ' ');
                    i++;
                }
                if (i < n) {
                    out.append(i + 1 < n ? "  " : " ");
                }
                i += 2;
            } else if (c == '"' && s.startsWith("\"\"\"", i)) {
                int end = s.indexOf("\"\"\"", i + 3);
                end = end < 0 ? n : end + 3;
                for (int k = i; k < end; k++) {
                    out.append(s.charAt(k) == '\n' ? '\n' : ' ');
                }
                i = end;
            } else if (c == '"' || c == '\'') {
                out.append(c);
                i++;
                while (i < n && s.charAt(i) != c && s.charAt(i) != '\n') {
                    if (s.charAt(i) == '\\') {
                        i++;
                        out.append(' ');
                    }
                    if (i < n) {
                        out.append(' ');
                        i++;
                    }
                }
                if (i < n && s.charAt(i) == c) {
                    out.append(c);
                    i++;
                }
            } else {
                out.append(c);
                i++;
            }
        }
        return out.toString();
    }
}
