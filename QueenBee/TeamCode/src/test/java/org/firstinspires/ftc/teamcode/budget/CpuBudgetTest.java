package org.firstinspires.ftc.teamcode.budget;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.core.LoopSection;
import org.firstinspires.ftc.teamcode.sim.IoCostTableTest;
import org.firstinspires.ftc.teamcode.sim.SimFiles;
import org.junit.Test;

import java.io.File;
import java.util.ArrayList;
import java.util.EnumSet;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Set;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

/**
 * Per-section compute budgets (TEST-PLAN.md 3.3, M2-PLAN.md 6, G16): {@link BudgetHarness} times the M1 scenarios
 * ({@code idle}, {@code driveQuiet}, {@code driveSquare}) with real nanoseconds; each row's laptop limit is its hub p95
 * budget (ARCHITECTURE.md 5.7, match column) over the row's {@link HubFactor} (F = 8 [est] until FL-03). A row whose
 * laptop limit is under 50 us joins the one "small sections" group (one {@code System.nanoTime} pair costs 20 to 30 ns
 * and the laptop clock jitters by microseconds), timed as the sum of its members per loop. Rows whose steps are not
 * built yet ({@code Robot} binds them to {@code stepNothing}) are listed "not built".
 *
 * <p>Modes from {@code qb.timing} (TEST-PLAN.md 2.3): {@code strict} (the laptop limit), {@code ci} (3x),
 * {@code report} (never fails). Every run writes {@code build/reports/budget.md} naming F's source.
 *
 * <p>Step 15 holds both the Driver Station text and Kinetic publishing, so their two match budgets (0.1 ms each) form
 * one row; step 3 on the sim includes the sim IOs' own bookkeeping, so its row is an upper bound on the robot's.
 */
public class CpuBudgetTest {
    /** Under this laptop limit a row is timed in the "small sections" group (TEST-PLAN.md 3.2), ns. */
    static final double SMALL_NS = 50_000.0;

    /** One budget row of TEST-PLAN.md 3.3. */
    static final class Row {
        final String name;
        final LoopSection[] sections;
        final double hubMs;
        final HubFactor.Family family;

        Row(String name, double hubMs, HubFactor.Family family, LoopSection... sections) {
            this.name = name;
            this.sections = sections;
            this.hubMs = hubMs;
            this.family = family;
        }
    }

    /** The rows (hub p95, match; ARCHITECTURE.md 5.7, TEST-PLAN.md 3.3). */
    static final Row[] ROWS = {
            new Row("Inputs bookkeeping, tuning diff, log record (3, 4)", 0.3, HubFactor.Family.OTHER,
                    LoopSection.READ, LoopSection.RECORD_INPUTS),
            new Row("Fusion (5)", 0.3, HubFactor.Family.FUSION, LoopSection.FUSION),
            new Row("Game model (6) and intent (7)", 0.3, HubFactor.Family.OTHER, LoopSection.GAME_MODEL,
                    LoopSection.INTENT),
            new Row("Shot solve and fire gate (8)", 1.0, HubFactor.Family.SHOT, LoopSection.SHOT),
            new Row("Superstructure and clearance (9)", 0.3, HubFactor.Family.OTHER, LoopSection.SUPERSTRUCTURE),
            new Row("Pedro follower or TeleOp mixer (10)", 0.8, HubFactor.Family.OTHER, LoopSection.DRIVE),
            new Row("Mechanism controllers (11)", 0.4, HubFactor.Family.OTHER, LoopSection.MECHANISMS),
            new Row("Driver Station text and Kinetic publishing, competition mode (15, 16)", 0.2,
                    HubFactor.Family.OTHER, LoopSection.PUBLISH, LoopSection.KINETIC_LOOP),
    };

    /** The whole-compute gate (steps 5 to 12 and 15): 4.0 ms on the hub (ARCHITECTURE.md 5.7). */
    static final Row WHOLE = new Row("Whole compute (5 to 12 and 15)", 4.0, HubFactor.Family.OTHER,
            LoopSection.FUSION, LoopSection.GAME_MODEL, LoopSection.INTENT, LoopSection.SHOT,
            LoopSection.SUPERSTRUCTURE, LoopSection.DRIVE, LoopSection.MECHANISMS, LoopSection.WORKER_POST,
            LoopSection.PUBLISH);

    /** One measured line of the report. */
    static final class Line {
        String scenario;
        String name;
        double limitNs;
        long[] pct;
        boolean over;
    }

    @Test
    public void sectionsStayInsideTheirBudgets() throws Exception {
        String mode = mode();
        double margin = margin(mode);
        HubFactor f = HubFactor.load();
        Set<LoopSection> notBuilt = notBuilt();
        List<Line> lines = new ArrayList<>();
        for (String scenario : BudgetHarness.SCENARIOS) {
            BudgetHarness.Run run = BudgetHarness.run(scenario);
            lines.addAll(measure(run, f, notBuilt, margin));
        }
        String md = report(mode, f, notBuilt, lines);
        File out = BudgetHarness.writeReport(md);
        System.out.print("CPU-BUDGET (" + out.getName() + ")\n" + md);
        if ("report".equals(mode)) {
            return;
        }
        StringBuilder over = new StringBuilder();
        for (Line l : lines) {
            if (l.over) {
                over.append(String.format(Locale.ROOT, "%s / %s: p95 %s us over the %s limit %s us (%s)%n",
                        l.scenario, l.name, BudgetHarness.us(l.pct[1]), mode, BudgetHarness.us((long) (l.limitNs
                                * margin)), f.source));
            }
        }
        assertEquals("compute over budget (qb.timing=" + mode + "):\n" + over, "", over.toString());
    }

    @Test
    public void hubFactorIsEightEstimatedWhileFl03IsMissing() {
        HubFactor f = HubFactor.load();
        System.out.println("CPU-BUDGET F: " + f.source);
        if (!f.measured) {
            assertTrue(f.source, f.source.startsWith("F = 8 [est]"));
            for (HubFactor.Family fam : HubFactor.Family.values()) {
                assertEquals(HubFactor.F_EST, f.f(fam), 0.0);
            }
        }
    }

    @Test
    public void hubFactorFromTheFixtureIsHubNsOverLaptopNsTimedInThisRun() {
        HubFactor f = HubFactor.of(IoCostTableTest.Fixtures.data(IoCostTableTest.Fixtures.CONSISTENT));
        System.out.print("CPU-BUDGET fixture F: " + f.describe());
        assertTrue(f.source, f.measured);
        assertTrue(f.source, f.source.contains("laptop ns timed in this run"));
        assertTrue(f.kernels().contains("K1"));
        for (String k : f.kernels()) {
            assertTrue(k + " F " + f.kernelF(k), f.kernelF(k) > 0 && Double.isFinite(f.kernelF(k)));
        }
        assertEquals(f.kernelF("K2"), f.f(HubFactor.Family.FUSION), 1e-12);
        assertEquals(f.kernelF("K5"), f.f(HubFactor.Family.PLANNER), 1e-12);
    }

    @Test
    public void familiesFollowTestPlan32() {
        Map<String, Double> hub = new LinkedHashMap<>();
        Map<String, Double> lap = new LinkedHashMap<>();
        String[] ids = {"K1", "K2", "K3", "K4", "K5", "K6", "K7"};
        double[] f = {4, 6, 8, 10, 12, 14, 16};
        for (int i = 0; i < ids.length; i++) {
            lap.put(ids[i], 100.0 * (i + 1));
            hub.put(ids[i], f[i] * 100.0 * (i + 1));
        }
        HubFactor h = HubFactor.of(hub, lap, "synthetic");
        assertTrue(h.measured);
        // Shot = K1 and K3 by summed time: (400 + 2400) / (100 + 300) = 7.
        assertEquals(7.0, h.f(HubFactor.Family.SHOT), 1e-12);
        assertEquals(6.0, h.f(HubFactor.Family.FUSION), 1e-12);
        assertEquals(12.0, h.f(HubFactor.Family.PLANNER), 1e-12);
        assertEquals("the median F", 10.0, h.f(HubFactor.Family.OTHER), 1e-12);
        HubFactor e = HubFactor.estimated("synthetic");
        assertFalse(e.measured);
        assertEquals(8.0, e.f(HubFactor.Family.SHOT), 0.0);
    }

    @Test
    public void smallRowsAreGroupedAndUnbuiltStepsAreFound() {
        Set<LoopSection> nb = notBuilt();
        assertFalse("M5 built the mechanism controllers (step 11): " + nb, nb.contains(LoopSection.MECHANISMS));
        assertFalse("M4 built the shot step: " + nb, nb.contains(LoopSection.SHOT));
        assertFalse(nb.contains(LoopSection.FUSION));
        assertFalse(nb.contains(LoopSection.DRIVE));
        // With F = 8: 0.3 ms / 8 = 37.5 us is under 50 us (grouped); 0.8 ms / 8 = 100 us is not.
        HubFactor f = HubFactor.estimated("synthetic");
        assertTrue(limitNs(ROWS[1], f) < SMALL_NS);
        assertFalse(limitNs(ROWS[5], f) < SMALL_NS);
        assertEquals(37_500.0, limitNs(ROWS[0], f), 1e-6);
        assertEquals(500_000.0, limitNs(WHOLE, f), 1e-6);
    }

    // ------------------------------------------------------------------------------------------------ measuring

    static String mode() {
        String m = System.getProperty("qb.timing", "strict");
        return "ci".equals(m) || "report".equals(m) ? m : "strict";
    }

    static double margin(String mode) {
        return "ci".equals(mode) ? 3.0 : 1.0;
    }

    static double limitNs(Row r, HubFactor f) {
        return r.hubMs * 1e6 / f.f(r.family);
    }

    /** The rows of one scenario: built rows over 50 us alone, the rest in one group, then the whole compute. */
    static List<Line> measure(BudgetHarness.Run run, HubFactor f, Set<LoopSection> notBuilt, double margin) {
        List<Line> out = new ArrayList<>();
        List<LoopSection> small = new ArrayList<>();
        double smallLimit = 0;
        StringBuilder smallNames = new StringBuilder();
        for (Row r : ROWS) {
            LoopSection[] built = built(r.sections, notBuilt);
            if (built.length == 0) {
                continue;
            }
            double limit = limitNs(r, f);
            if (limit < SMALL_NS) {
                for (LoopSection s : built) {
                    small.add(s);
                }
                smallLimit += limit;
                smallNames.append(smallNames.length() == 0 ? "" : "; ").append(r.name);
                continue;
            }
            out.add(line(run, r.name, built, limit, margin));
        }
        if (!small.isEmpty()) {
            out.add(0, line(run, "Small sections: " + smallNames, small.toArray(new LoopSection[0]), smallLimit,
                    margin));
        }
        out.add(line(run, WHOLE.name, built(WHOLE.sections, notBuilt), limitNs(WHOLE, f), margin));
        return out;
    }

    static Line line(BudgetHarness.Run run, String name, LoopSection[] sections, double limitNs, double margin) {
        Line l = new Line();
        l.scenario = run.scenario;
        l.name = name;
        l.limitNs = limitNs;
        l.pct = BudgetHarness.percentiles(run.sum(sections));
        l.over = l.pct[1] > limitNs * margin;
        return l;
    }

    static LoopSection[] built(LoopSection[] sections, Set<LoopSection> notBuilt) {
        List<LoopSection> out = new ArrayList<>();
        for (LoopSection s : sections) {
            if (!notBuilt.contains(s)) {
                out.add(s);
            }
        }
        return out.toArray(new LoopSection[0]);
    }

    /** The steps {@code Robot} binds to {@code stepNothing} (read from its source, so the list follows the code). */
    static Set<LoopSection> notBuilt() {
        String src = SimFiles.read(new File(SimFiles.teamMainDir(), "Robot.java"));
        Matcher m = Pattern.compile("steps\\[LoopSection\\.(\\w+)\\.ordinal\\(\\)\\]\\s*=\\s*this::stepNothing")
                .matcher(src);
        Set<LoopSection> out = EnumSet.noneOf(LoopSection.class);
        while (m.find()) {
            out.add(LoopSection.valueOf(m.group(1)));
        }
        return out;
    }

    static String report(String mode, HubFactor f, Set<LoopSection> notBuilt, List<Line> lines) {
        double margin = margin(mode);
        StringBuilder b = new StringBuilder();
        b.append("# CPU budget (CpuBudgetTest)\n\n");
        b.append("- Mode: `qb.timing=").append(mode).append("` (limit x ").append(margin)
                .append("report".equals(mode) ? ", never fails" : "").append(")\n");
        b.append("- Hub factor: ").append(f.describe().replace("\n", "\n  ").trim()).append('\n');
        b.append("- Harness: ").append(BudgetHarness.WARM_UP).append(" warm-up and ").append(BudgetHarness.TIMED)
                .append(" timed loops per scenario, real nanoseconds in LoopTimer, IDEAL sim timing, Kinetic in"
                        + " competition mode\n");
        b.append("- Not built (no budget yet): ");
        List<String> nb = new ArrayList<>();
        for (Row r : ROWS) {
            if (built(r.sections, notBuilt).length == 0) {
                nb.add(r.name);
            }
        }
        b.append(nb.isEmpty() ? "none" : String.join("; ", nb)).append("\n\n");
        b.append("| Scenario | Section | p50 us | p95 us | p99 us | max us | Laptop limit us | Result |\n");
        b.append("|---|---|---|---|---|---|---|---|\n");
        for (Line l : lines) {
            b.append("| ").append(l.scenario).append(" | ").append(l.name).append(" | ")
                    .append(BudgetHarness.us(l.pct[0])).append(" | ").append(BudgetHarness.us(l.pct[1])).append(" | ")
                    .append(BudgetHarness.us(l.pct[2])).append(" | ").append(BudgetHarness.us(l.pct[3])).append(" | ")
                    .append(BudgetHarness.us((long) l.limitNs)).append(" | ")
                    .append(l.over ? "OVER" : "ok").append(" |\n");
        }
        return b.toString();
    }
}
