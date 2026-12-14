package org.firstinspires.ftc.teamcode.kinetic;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import java.io.File;
import java.io.IOException;
import java.io.UncheckedIOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Set;
import java.util.regex.Matcher;
import java.util.regex.Pattern;
import java.util.stream.Collectors;
import java.util.stream.Stream;

import org.junit.Test;

/**
 * The gap-adapter registry check (KINETIC-PLAN.md 3.3 and 25; M0-NOTES.md N12; M1-PLAN.md G17):
 * <ul>
 * <li>every team source file headed {@code KINETIC-GAP <id>} (anywhere in the team main code, not only
 * {@code kinetic/gaps}) names an id that a row of KINETIC-PLAN.md 25 lists;</li>
 * <li>every such id appears in {@code docs/design/kinetic-requests.md};</li>
 * <li>every registry row whose adapter file exists carries a header naming one of that row's ids.</li>
 * </ul>
 * Rows whose adapter is not built yet are pending, not failures: the adapters arrive with the milestones that need them,
 * so the test is near-vacuous until the first one lands (M1-PLAN.md G17). The registry is read from the design file at
 * test time, so a registry change in the design is checked without a code change.
 */
public class GapRegistryTest {
    static final String ROOT_PACKAGE_PATH = "org/firstinspires/ftc/teamcode";
    static final Pattern HEADER = Pattern.compile("KINETIC-GAP\\s+([A-Z][A-Z0-9]*(?:-[A-Z0-9]+)?)\\b");
    static final Pattern ID = Pattern.compile("\\b(G\\d+|B\\d+|SOLO-[A-Z])\\b");
    static final Pattern TICKED_PATH = Pattern.compile("`([A-Za-z0-9_./-]+/[A-Za-z0-9_.-]+)`");

    /** One registry row: its ids and the adapter path (relative to the team package, or to the repo for a .md file). */
    static final class Row {
        final Set<String> ids;
        final String path;

        Row(Set<String> ids, String path) {
            this.ids = ids;
            this.path = path;
        }
    }

    @Test
    public void headersMatchTheRegistryAndTheRequests() {
        File repo = repoRoot();
        String plan = read(new File(repo, "docs/design/KINETIC-PLAN.md").toPath());
        String requests = read(new File(repo, "docs/design/kinetic-requests.md").toPath());
        List<Row> rows = parseRegistry(plan);
        assertTrue("KINETIC-PLAN.md 25 registry has no rows", rows.size() >= 5);
        Set<String> registryIds = new LinkedHashSet<>();
        for (Row r : rows) {
            registryIds.addAll(r.ids);
        }

        List<String> bad = new ArrayList<>();
        File main = new File(projectRoot(), "TeamCode/src/main/java/" + ROOT_PACKAGE_PATH);
        for (Path p : javaFiles(main)) {
            String text = read(p);
            Matcher m = HEADER.matcher(text);
            while (m.find()) {
                String id = m.group(1);
                String rel = main.toPath().relativize(p).toString().replace('\\', '/');
                if (!registryIds.contains(id)) {
                    bad.add(rel + " is headed KINETIC-GAP " + id + ", which KINETIC-PLAN.md 25 does not list");
                }
                if (!Pattern.compile("\\b" + Pattern.quote(id) + "\\b").matcher(requests).find()) {
                    bad.add(rel + " is headed KINETIC-GAP " + id + ", which kinetic-requests.md does not list");
                }
            }
        }

        int pending = 0;
        for (Row r : rows) {
            if (r.path == null) {
                continue;
            }
            File f = r.path.endsWith(".md") ? new File(repo, r.path) : new File(main, r.path + ".java");
            if (!f.isFile()) {
                pending++;
                continue;
            }
            bad.addAll(rowProblems(r, read(f.toPath())));
        }
        if (!bad.isEmpty()) {
            fail("gapRegistry: " + bad.size() + " violation(s)\n  " + String.join("\n  ", bad));
        }
        System.out.println("GapRegistryTest: " + rows.size() + " registry rows, " + pending + " adapters not built yet");
    }

    @Test
    public void theParserReadsTheRegistryShapes() {
        String plan = "## 24. Other\n| x | y |\n## 25. Gap adapters (the registry)\n\ntext\n\n"
                + "| Gap | Adapter | Size [est] | Removal step |\n|---|---|---|---|\n"
                + "| G2, G20 | `gaps/ShotPredictionTopics`: arrays | 80 lines | delete |\n"
                + "| G32 | `subsystems/WheelSpeedObserver` (not in `kinetic/gaps`) | 120 lines | x |\n"
                + "| G9 | (dropped) | 0 lines | none |\n"
                + "| G26 (SOLO-C) | `docs/beta/LIBRARY-OPMODE-SAFETY.md` (a checklist) | 1 page | x |\n"
                + "| 1.9.0 self-check | `gaps/SelfCheckFlags` | 40 lines | x |\n"
                + "\n## 26. Next\n| G99 | `gaps/Nope` | | |\n";
        List<Row> rows = parseRegistry(plan);
        assertEquals(5, rows.size());
        assertTrue(rows.get(0).ids.contains("G2") && rows.get(0).ids.contains("G20"));
        assertEquals("kinetic/gaps/ShotPredictionTopics", rows.get(0).path);
        assertEquals("subsystems/WheelSpeedObserver", rows.get(1).path);
        assertEquals(null, rows.get(2).path);
        assertTrue(rows.get(3).ids.contains("SOLO-C"));
        assertEquals("docs/beta/LIBRARY-OPMODE-SAFETY.md", rows.get(3).path);
        assertTrue(rows.get(4).ids.isEmpty());

        Row g10 = new Row(new LinkedHashSet<>(java.util.Collections.singletonList("G10")), "kinetic/gaps/WallRayDrawing");
        assertEquals(0, rowProblems(g10, "// KINETIC-GAP G10: remove when ...\nclass WallRayDrawing {}").size());
        assertEquals(1, rowProblems(g10, "class WallRayDrawing {}").size());
        assertEquals(1, rowProblems(g10, "// KINETIC-GAP G12: remove when ...\nclass WallRayDrawing {}").size());
    }

    static List<String> rowProblems(Row r, String text) {
        List<String> out = new ArrayList<>();
        Matcher m = HEADER.matcher(text);
        boolean ok = false;
        while (m.find()) {
            ok |= r.ids.contains(m.group(1));
        }
        if (!ok && !r.ids.isEmpty()) {
            out.add(r.path + " is in the registry for " + r.ids + " but carries no matching KINETIC-GAP header");
        }
        return out;
    }

    /** The table rows of KINETIC-PLAN.md 25. */
    static List<Row> parseRegistry(String plan) {
        int start = plan.indexOf("\n## 25.");
        assertTrue("KINETIC-PLAN.md has no section 25", start >= 0);
        int end = plan.indexOf("\n## ", start + 5);
        String sec = plan.substring(start, end < 0 ? plan.length() : end);
        List<Row> rows = new ArrayList<>();
        boolean header = true;
        for (String line : sec.split("\n")) {
            if (!line.startsWith("|")) {
                continue;
            }
            if (header) {
                header = false;
                continue;
            }
            if (line.startsWith("|---") || line.startsWith("| ---")) {
                continue;
            }
            String[] cells = line.split("\\|", -1);
            if (cells.length < 3) {
                continue;
            }
            Set<String> ids = new LinkedHashSet<>();
            Matcher im = ID.matcher(cells[1]);
            while (im.find()) {
                ids.add(im.group(1));
            }
            String path = null;
            Matcher pm = TICKED_PATH.matcher(cells[2]);
            if (pm.find()) {
                path = pm.group(1);
                if (path.startsWith("gaps/")) {
                    path = "kinetic/" + path;
                }
            }
            rows.add(new Row(ids, path));
        }
        return rows;
    }

    static File projectRoot() {
        File d = new File(System.getProperty("user.dir")).getAbsoluteFile();
        while (d != null && !new File(d, "settings.gradle").isFile()) {
            d = d.getParentFile();
        }
        assertNotNull("project root (settings.gradle) not found", d);
        return d;
    }

    static File repoRoot() {
        File r = projectRoot().getParentFile();
        assertTrue("repo root with docs/design not found", r != null && new File(r, "docs/design").isDirectory());
        return r;
    }

    static List<Path> javaFiles(File dir) {
        try (Stream<Path> s = Files.walk(dir.toPath())) {
            return s.filter(p -> p.toString().endsWith(".java")).sorted().collect(Collectors.toList());
        } catch (IOException e) {
            throw new UncheckedIOException(e);
        }
    }

    static String read(Path p) {
        try {
            return new String(Files.readAllBytes(p), StandardCharsets.UTF_8).replace("\r", "");
        } catch (IOException e) {
            throw new UncheckedIOException(e);
        }
    }
}
