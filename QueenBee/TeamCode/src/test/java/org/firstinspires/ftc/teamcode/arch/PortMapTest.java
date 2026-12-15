package org.firstinspires.ftc.teamcode.arch;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import java.io.File;
import java.util.ArrayList;
import java.util.Collections;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

import org.firstinspires.ftc.teamcode.arch.SourceScan.JavaFile;
import org.firstinspires.ftc.teamcode.core.PortedFrom;
import org.junit.Test;

/**
 * Provenance check (PORT-MAP.md rule P1 and 14.3; M0-NOTES.md N3): the {@code @PortedFrom} annotations and the PORT-MAP.md
 * section 4 table (the skeleton class map) stay in step.
 * <ul>
 *   <li>Every class with {@code @PortedFrom("skeleton:<path>")} has a row for {@code <path>}; the row's fate is AS IS or
 *       ADAPT, or REPLACE with {@code retireIn} set (a REPLACE class kept only because a kept class or test still uses it).</li>
 *   <li>Every row with fate AS IS or ADAPT has an annotated class, unless the class was deleted in M0 on purpose
 *       ({@link #DELETED_IN_M0}, each with its reason).</li>
 * </ul>
 * The annotation is read by reflection (it is kept at run time). Only section 4 is parsed; the StarterBot rows of section 3
 * join when M1 starts the StarterBot ports (M0-NOTES.md N7).
 */
public class PortMapTest {
    /** Skeleton classes with fate AS IS or ADAPT that M0 deleted on purpose, and why. */
    static final Map<String, String> DELETED_IN_M0 = new LinkedHashMap<>();

    static {
        DELETED_IN_M0.put("config/ModuleWiring",
                "its rules 15 and 21 moved into the tools/qbdata/emit.py rule check (M0-PLAN.md 3.2 and 4.6)");
    }

    /**
     * Skeleton classes with fate ADAPT that M5 merged into another adapted class (whose own {@code @PortedFrom} names a
     * different row, and the annotation is not repeatable): the row's path to the class it lives in now.
     */
    static final Map<String, String> MERGED_IN_M5 = new LinkedHashMap<>();

    static {
        MERGED_IN_M5.put("logic/indexer/PurgeCheck", "superstructure.IndexMachine");
        MERGED_IN_M5.put("logic/turret/TurretStallWatch", "superstructure.TurretZero");
    }

    private static final Pattern PORTED_FROM = Pattern.compile("@PortedFrom\\s*\\(");
    private static final Pattern TICKED = Pattern.compile("`([^`]+)`");

    /** One row of the section 4 class table, expanded to one entry per class. */
    static final class Row {
        final String path;
        final String fate;
        final int line;

        Row(String path, String fate, int line) {
            this.path = path;
            this.fate = fate;
            this.line = line;
        }
    }

    @Test
    public void everyPortedClassHasARowWithAFateThatAllowsIt() throws Exception {
        Map<String, Row> rows = skeletonRows();
        List<String> bad = new ArrayList<>();
        for (Map.Entry<String, PortedFrom> e : skeletonAnnotations().entrySet()) {
            String cls = e.getKey();
            PortedFrom pf = e.getValue();
            String path = skeletonPath(pf.value());
            Row row = rows.get(path);
            if (row == null) {
                bad.add(cls + " says @PortedFrom(\"" + pf.value() + "\") but PORT-MAP.md section 4 has no row for " + path);
                continue;
            }
            boolean kept = row.fate.equals("AS IS") || row.fate.equals("ADAPT");
            boolean replaceKeptForNow = row.fate.startsWith("REPLACE") && !pf.retireIn().isEmpty();
            if (!kept && !replaceKeptForNow) {
                bad.add(cls + ": PORT-MAP.md line " + row.line + " gives " + path + " the fate '" + row.fate
                        + "'; a REPLACE class may stay only with retireIn set");
            }
            if (!pf.retireIn().isEmpty() && !pf.retireIn().matches("M[1-9]")) {
                bad.add(cls + ": retireIn '" + pf.retireIn() + "' is not a milestone M1 to M9");
            }
        }
        assertNoViolations(bad);
    }

    @Test
    public void everyKeptSkeletonRowHasAnAnnotatedClass() throws Exception {
        Map<String, Row> rows = skeletonRows();
        List<String> annotated = new ArrayList<>();
        for (PortedFrom pf : skeletonAnnotations().values()) {
            annotated.add(skeletonPath(pf.value()));
        }
        List<String> bad = new ArrayList<>();
        for (Row row : rows.values()) {
            boolean kept = row.fate.equals("AS IS") || row.fate.equals("ADAPT");
            if (kept && !annotated.contains(row.path) && !DELETED_IN_M0.containsKey(row.path)
                    && !MERGED_IN_M5.containsKey(row.path)) {
                bad.add("PORT-MAP.md line " + row.line + ": " + row.path + " (" + row.fate
                        + ") has no class with @PortedFrom(\"skeleton:" + row.path + ".java\")");
            }
        }
        for (Map.Entry<String, String> m : MERGED_IN_M5.entrySet()) {
            try {
                Class.forName(SourceScan.ROOT_PACKAGE + "." + m.getValue());
            } catch (ClassNotFoundException e) {
                bad.add(m.getKey() + " is listed as merged into " + m.getValue() + ", which does not exist");
            }
            if (annotated.contains(m.getKey())) {
                bad.add(m.getKey() + " is listed as merged in M5 but a class still says it was ported from it");
            }
        }
        for (String path : DELETED_IN_M0.keySet()) {
            if (annotated.contains(path)) {
                bad.add(path + " is listed as deleted in M0 but a class still says it was ported from it");
            }
        }
        assertNoViolations(bad);
    }

    @Test
    public void annotationsAreReadableAtRunTime() throws Exception {
        PortedFrom pf = Class.forName(SourceScan.ROOT_PACKAGE + ".subsystems.TurretWrap").getAnnotation(PortedFrom.class);
        assertNotNull("@PortedFrom must be RUNTIME-retained", pf);
        assertEquals("skeleton:logic/turret/TurretWrap.java", pf.value());
        assertEquals("", pf.retireIn());
    }

    @Test
    public void tableParserExpandsSharedFolders() {
        Map<String, Row> rows = parseSection4(
                "## 4. Skeleton class map\n\n"
                        + "| Skeleton package | Section 20 | x | y |\n|---|---|---|---|\n| `config` | KEEP | z | Yes |\n\n"
                        + "| Skeleton class | Fate | New home | What changes |\n|---|---|---|---|\n"
                        + "| `logic/auto/AutoRoute`, `Step`, `StepKind` | ADAPT | `auto/routes/*` | x |\n"
                        + "| `subsystems/*Subsystem` (10 classes) | REPLACE (rebuild on IO) | x | |\n"
                        + "| `logic/auto/RouteCatalog` | REPLACE content, keep role | x | |\n"
                        + "## 5. Next\n| `a/B` | ADAPT | x | |\n");
        assertEquals(4, rows.size());
        assertEquals("ADAPT", rows.get("logic/auto/StepKind").fate);
        assertEquals("REPLACE content, keep role", rows.get("logic/auto/RouteCatalog").fate);
        assertFalse(rows.containsKey("config"));
        assertFalse(rows.containsKey("a/B"));
    }

    // ------------------------------------------------------------------------------------------------------- helpers

    /** Class name to annotation, for every team main class that says {@code @PortedFrom("skeleton:...")}. */
    static Map<String, PortedFrom> skeletonAnnotations() throws ClassNotFoundException {
        Map<String, PortedFrom> out = new LinkedHashMap<>();
        ClassLoader loader = PortMapTest.class.getClassLoader();
        for (JavaFile f : SourceScan.teamMainFiles()) {
            if (!PORTED_FROM.matcher(f.code).find()) {
                continue;
            }
            Class<?> c = Class.forName(f.className(), false, loader);
            PortedFrom pf = c.getAnnotation(PortedFrom.class);
            assertNotNull(f.rel + " has @PortedFrom in its source but not on its top-level class", pf);
            if (pf.value().startsWith("skeleton:")) {
                out.put(f.className(), pf);
            }
        }
        assertFalse("no @PortedFrom(\"skeleton:...\") class found: is the source scan pointed at the right folder?",
                out.isEmpty());
        return out;
    }

    /** "skeleton:logic/turret/TurretWrap.java" to "logic/turret/TurretWrap". */
    static String skeletonPath(String value) {
        String p = value.substring("skeleton:".length());
        return p.endsWith(".java") ? p.substring(0, p.length() - ".java".length()) : p;
    }

    static Map<String, Row> skeletonRows() {
        File portMap = new File(SourceScan.repoRoot(), "docs/design/PORT-MAP.md");
        assertTrue("docs/design/PORT-MAP.md is missing (PortMapTest reads its section 4 table)", portMap.isFile());
        Map<String, Row> rows = parseSection4(SourceScan.read(portMap.toPath()));
        assertFalse("PORT-MAP.md section 4 has no 'Skeleton class | Fate' table", rows.isEmpty());
        return rows;
    }

    /**
     * Parses the "| Skeleton class | Fate | ..." table of section 4. A first cell lists one or more ticked names; the first
     * has the folder ({@code logic/auto/AutoRoute}) and later names without a folder share it ({@code Step}). Wildcard
     * names ({@code subsystems/*Subsystem}) are skipped (their fate is never AS IS or ADAPT).
     */
    static Map<String, Row> parseSection4(String md) {
        Map<String, Row> rows = new LinkedHashMap<>();
        String[] lines = md.split("\n", -1);
        boolean inSection = false;
        boolean inTable = false;
        for (int i = 0; i < lines.length; i++) {
            String line = lines[i];
            if (line.startsWith("## ")) {
                inSection = line.startsWith("## 4.");
                inTable = false;
                continue;
            }
            if (!inSection) {
                continue;
            }
            if (!line.startsWith("|")) {
                inTable = false;
                continue;
            }
            String[] cells = line.split("\\|", -1);
            if (cells.length < 3) {
                continue;
            }
            String first = cells[1].trim();
            if (first.equals("Skeleton class")) {
                inTable = true;
                continue;
            }
            if (!inTable || first.startsWith("---")) {
                continue;
            }
            String fate = cells[2].trim();
            String folder = "";
            Matcher m = TICKED.matcher(first);
            while (m.find()) {
                String name = m.group(1).trim();
                if (name.contains("*")) {
                    continue;
                }
                String path;
                int slash = name.lastIndexOf('/');
                if (slash >= 0) {
                    folder = name.substring(0, slash + 1);
                    path = name;
                } else {
                    path = folder + name;
                }
                rows.put(path, new Row(path, fate, i + 1));
            }
        }
        return Collections.unmodifiableMap(rows);
    }

    private static void assertNoViolations(List<String> bad) {
        if (!bad.isEmpty()) {
            fail(bad.size() + " provenance problem(s)\n  " + String.join("\n  ", bad));
        }
    }
}
