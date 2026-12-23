package org.firstinspires.ftc.teamcode.arch;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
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
import java.util.Comparator;
import java.util.List;
import java.util.function.Function;
import java.util.regex.Matcher;
import java.util.regex.Pattern;
import java.util.stream.Collectors;
import java.util.stream.Stream;

/** Source-scan helpers for the {@code arch} tests. Unit tests run with {@code TeamCode/} as the working directory. */
final class SourceScan {
    static final String ROOT_PACKAGE = "org.firstinspires.ftc.teamcode";
    private static final Pattern IMPORT = Pattern.compile("(?m)^\\s*import\\s+(static\\s+)?([\\w.]+(?:\\.\\*)?)\\s*;");

    private SourceScan() {
    }

    /** One Java source file. */
    static final class JavaFile {
        /** Path under the scanned root with '/', for example {@code shot/FireGate.java}. */
        final String rel;
        /** Package path under the root, for example {@code config/generated}; "" for the root. */
        final String pkg;
        final String name;
        final String text;
        /** The text with comments and string and char literals blanked, so indexes and line numbers still match. */
        final String code;

        JavaFile(String rel, String text) {
            this.rel = rel;
            int slash = rel.lastIndexOf('/');
            this.pkg = slash < 0 ? "" : rel.substring(0, slash);
            this.name = rel.substring(slash + 1, rel.length() - ".java".length());
            this.text = text;
            this.code = stripCommentsAndStrings(text);
        }

        String className() {
            return ROOT_PACKAGE + "." + (pkg.isEmpty() ? "" : pkg.replace('/', '.') + ".") + name;
        }

        /** Imported names, static imports included. */
        List<String> imports() {
            List<String> out = new ArrayList<>();
            Matcher m = IMPORT.matcher(code);
            while (m.find()) {
                out.add(m.group(2));
            }
            return out;
        }

        /** {@link #code} with the package and import lines blanked too. */
        String body() {
            StringBuilder out = new StringBuilder(code);
            Matcher m = Pattern.compile("(?m)^[ \\t]*(import|package)\\s[^;]*;").matcher(code);
            while (m.find()) {
                for (int i = m.start(); i < m.end(); i++) {
                    if (out.charAt(i) != '\n') {
                        out.setCharAt(i, ' ');
                    }
                }
            }
            return out.toString();
        }

        /** "rel:line" of a character index. */
        String at(int index) {
            return rel + ":" + (1 + code.substring(0, index).replaceAll("[^\n]", "").length());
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

    /** The git repo root. */
    static File repoRoot() {
        File r = projectRoot().getParentFile();
        assertTrue("repo root with docs/ not found above " + projectRoot(),
                r != null && new File(r, "docs").isDirectory());
        return r;
    }

    static File teamMainDir() {
        return new File(projectRoot(), "TeamCode/src/main/java/" + ROOT_PACKAGE.replace('.', '/'));
    }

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
        out.sort(Comparator.comparing(f -> f.rel));
        return out;
    }

    /** The team main file at {@code rel}. */
    static JavaFile mainFile(String rel) {
        File f = new File(teamMainDir(), rel);
        assertTrue(rel + " is missing", f.isFile());
        return new JavaFile(rel, read(f.toPath()));
    }

    /** One violation per match of {@code p} in {@code code} (the file's code or body). */
    static List<String> matches(JavaFile f, String code, Pattern p, String why) {
        List<String> out = new ArrayList<>();
        Matcher m = p.matcher(code);
        while (m.find()) {
            out.add(f.at(m.start()) + " '" + m.group().trim() + "' " + why);
        }
        return out;
    }

    /** No team main file breaks {@code rule}. */
    static void assertClean(Function<JavaFile, List<String>> rule) {
        List<String> bad = new ArrayList<>();
        for (JavaFile f : teamMainFiles()) {
            bad.addAll(rule.apply(f));
        }
        assertNoViolations(bad);
    }

    static void assertNoViolations(List<String> bad) {
        assertTrue(bad.size() + " violation(s)\n  " + String.join("\n  ", bad), bad.isEmpty());
    }

    /** {@code rule} refuses each piece of code in a file at {@code rel}. */
    static void assertCaught(Function<JavaFile, List<String>> rule, String rel, String... codes) {
        for (String code : codes) {
            assertFalse(rel + " must be refused: " + code, rule.apply(new JavaFile(rel, code)).isEmpty());
        }
    }

    /** {@code rule} accepts each piece of code in a file at {@code rel}. */
    static void assertPasses(Function<JavaFile, List<String>> rule, String rel, String... codes) {
        for (String code : codes) {
            assertEquals(rel + " must pass: " + code, Collections.emptyList(), rule.apply(new JavaFile(rel, code)));
        }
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
