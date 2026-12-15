package org.firstinspires.ftc.teamcode.budget;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.shared.fieldmath.FieldLabData;
import org.firstinspires.ftc.shared.fieldmath.FieldLabJson;
import org.firstinspires.ftc.shared.fieldmath.FieldLabKeys;
import org.firstinspires.ftc.teamcode.core.TxKind;
import org.firstinspires.ftc.teamcode.sim.IoCostTable;
import org.firstinspires.ftc.teamcode.sim.IoCostTableTest;
import org.firstinspires.ftc.teamcode.sim.SimFiles;
import org.junit.Test;

import java.io.File;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;

/**
 * The sim prediction of TEST-PLAN.md 3.8 (M2-PLAN.md G20): for each case of {@code budget/tx-golden.json}, the
 * predicted loop period is the golden transaction counts per loop times the cost table's per-kind p50 costs plus the
 * hub compute p50 (ARCHITECTURE.md 5.7: 3.6 ms), and the same with p95 costs plus the compute p95 gate (4.0 ms); never
 * below the loop floor T. It must meet ARCHITECTURE.md 5.7's gate targets: <b>p50 20 ms or less, p95 28 ms or less</b>.
 * A failing case names the ARCHITECTURE.md 5.7 levers that would close the gap (each lever's saving in transactions is
 * a fixed number here [est]).
 *
 * <p>Report only while the table is estimated (the empty {@code data/fieldlab.json}). <b>Hard</b> once every
 * transaction kind the golden cases use has at least one measured fine cost (M2 review M2): an optional bracket sensor
 * that FL-01 could not time (the Color V3, the REV 2m) keeps its middle-case value inside its kind's mixture, and the
 * report names it, but it no longer keeps the gate soft. When FL-01 data exists and a used kind has no measured cost
 * at all, the test fails and names the kind, so the gate never stays soft without a word. The hard path is proven on
 * the synthetic measured fixture (passes), on the same fixture without {@code i2cColorV3} (still hard), and on the
 * doubled-cost twin (fails and names levers).
 */
public class LoopPeriodPredictionTest {
    static final double GATE_P50_MS = 20.0;
    static final double GATE_P95_MS = 28.0;
    /** Whole compute p95 gate, ms (ARCHITECTURE.md 5.7, TEST-PLAN.md 3.3). */
    static final double COMPUTE_P95_MS = 4.0;

    /** ARCHITECTURE.md 5.7 levers, in order, with their saving per loop [est]. */
    static final String[] LEVERS = {
            "1 one signal for both turret servos (1 write per loop)",
            "2 raise the drive write threshold while Pedro follows (2 writes per loop) [est]",
            "3 pace I2C harder (front REV 2m only while docking; IMU every 50th loop)",
            "4 move every-loop actuators to the Control Hub (2 writes from EH to CH) [est]",
            "5 webcam pipeline only while collecting (hub CPU; not counted here)",
            "6 an asynchronous hardware library (not counted here)"};

    /** One case's prediction. */
    static final class Prediction {
        String name;
        double txPerLoop;
        double p50Ms;
        double p95Ms;
        boolean pass;
        String levers = "";
        double[] perLoop;
    }

    /** Whether the gate is hard on a table, and the fine costs it leaves at the middle case. */
    static final class Hardness {
        boolean hard;
        /** Used kinds with no measured fine cost at all. */
        final List<String> unmeasuredKinds = new ArrayList<>();
        /** Fine costs of used kinds that stay at the middle case (named in the report). */
        final List<String> middleCaseFine = new ArrayList<>();
    }

    /** Hard when every kind any golden case uses has at least one measured fine cost. */
    static Hardness hardness(IoCostTable t, List<Prediction> out) {
        Hardness h = new Hardness();
        for (TxKind k : TxKind.values()) {
            boolean used = false;
            for (Prediction p : out) {
                used |= p.perLoop[k.ordinal()] > 0;
            }
            if (!used) {
                continue;
            }
            if (!t.kindMeasured(k)) {
                h.unmeasuredKinds.add(k.name());
                continue;
            }
            for (int i = 0; i < t.mixSize(k); i++) {
                int f = t.mixFine(k, i);
                if (!t.fineMeasured(f) && !h.middleCaseFine.contains(IoCostTable.FINE_KEYS[f])) {
                    h.middleCaseFine.add(IoCostTable.FINE_KEYS[f]);
                }
            }
        }
        h.hard = h.unmeasuredKinds.isEmpty() && (t.measured || t.partly);
        return h;
    }

    @Test
    public void goldenCasesMeetTheGateOnceCostsAreMeasured() {
        IoCostTable t = IoCostTable.load();
        assertHardOrReportOnly(t);
    }

    /** The gate on one table: report only without FL-01 data, hard once every used kind is measured. */
    static void assertHardOrReportOnly(IoCostTable t) {
        List<Prediction> out = predictAll(t);
        Hardness h = hardness(t, out);
        String report = report(t, out, h);
        System.out.print(report);
        if (!t.measured && !t.partly) {
            assertTrue("estimated costs: report only (" + t.source + ")", t.source.contains("estimated"));
            return;
        }
        assertTrue("FL-01 data exists but the gate cannot turn hard: no measured cost for " + h.unmeasuredKinds
                + " (run FL-01 for them). " + report, h.hard);
        for (Prediction p : out) {
            assertTrue(report, p.pass);
        }
    }

    @Test
    public void theHardPathPassesOnTheMeasuredFixture() {
        IoCostTable t = IoCostTable.load(IoCostTableTest.Fixtures.file(IoCostTableTest.Fixtures.CONSISTENT));
        assertTrue(t.source, t.measured);
        List<Prediction> out = predictAll(t);
        String report = report(t, out);
        System.out.print(report);
        assertEquals(3, out.size());
        assertTrue(report, hardness(t, out).hard);
        for (Prediction p : out) {
            assertTrue(report, p.pass);
            assertTrue(p.name + " p50 <= p95", p.p50Ms <= p95(p));
        }
    }

    @Test
    public void theGateIsHardWithoutAnOptionalBracketSensor() {
        // The measured fixture without the Color V3 (an optional bracket sensor FL-01 skips when absent).
        Map<String, Object> full = castMap(FieldLabJson.parse(SimFiles.read(
                IoCostTableTest.Fixtures.file(IoCostTableTest.Fixtures.CONSISTENT))));
        Map<String, Object> tx = castMap(castMap(full.get(FieldLabKeys.VALUES)).get(FieldLabKeys.TX_COSTS));
        assertTrue(tx.remove(FieldLabKeys.Tx.I2C_COLOR_V3) != null);
        IoCostTable t = IoCostTable.of(FieldLabData.parse(FieldLabJson.write(full) + "\n"));
        assertFalse("the table is no longer fully measured", t.measured);
        assertTrue(t.partly);
        List<Prediction> out = predictAll(t);
        Hardness h = hardness(t, out);
        String report = report(t, out, h);
        System.out.print(report);
        assertTrue("hard without the Color V3: " + report, h.hard);
        assertTrue(report, report.contains("i2cColorV3"));
        assertHardOrReportOnly(t);
    }

    @Test
    public void fieldLabDataWithAnUnmeasuredUsedKindFailsLoudly() {
        IoCostTable t = IoCostTable.load(IoCostTableTest.Fixtures.file(IoCostTableTest.Fixtures.PARTIAL));
        List<Prediction> out = predictAll(t);
        Hardness h = hardness(t, out);
        if (h.unmeasuredKinds.isEmpty()) {
            return; // the golden cases use only kinds the partial fixture measures
        }
        assertFalse(h.hard);
        try {
            assertHardOrReportOnly(t);
        } catch (AssertionError e) {
            assertTrue(e.getMessage(), e.getMessage().contains("cannot turn hard"));
            return;
        }
        throw new AssertionError("a partly measured table that cannot turn hard must fail");
    }

    @SuppressWarnings("unchecked")
    private static Map<String, Object> castMap(Object o) {
        return (Map<String, Object>) o;
    }

    @Test
    public void theHardPathFailsOnASlowTableAndNamesTheLevers() {
        IoCostTable t = IoCostTable.load(IoCostTableTest.Fixtures.file(IoCostTableTest.Fixtures.DOUBLED));
        assertTrue(t.source, t.measured);
        List<Prediction> out = predictAll(t);
        String report = report(t, out);
        System.out.print(report);
        Prediction quiet = byName(out, "DRIVING_QUIET");
        assertFalse("doubled costs fail the gate while driving: " + report, quiet.pass);
        assertTrue(quiet.levers, quiet.levers.startsWith("levers"));
        assertTrue(quiet.levers, quiet.levers.contains("1 one signal"));
    }

    @Test
    public void theEstimatedMiddleCaseMatchesArchitecture57() {
        // ARCHITECTURE.md 5.7: a quiet loop of about 10 transactions is about 19 ms in the middle case. The M1 golden
        // driving case has about 6 per loop (no turret, flywheel, or paced front sensor yet), so it is lower.
        IoCostTable t = IoCostTable.middleCase();
        Prediction q = byName(predictAll(t), "DRIVING_QUIET");
        assertTrue(q.txPerLoop + " transactions", q.txPerLoop > 5.0 && q.txPerLoop < 7.0);
        assertTrue(q.p50Ms + " ms", q.p50Ms > 12.0 && q.p50Ms < 19.0);
        assertTrue(q.pass);
    }

    // ------------------------------------------------------------------------------------------------ prediction

    static double p95(Prediction p) {
        return p.p95Ms;
    }

    static Prediction byName(List<Prediction> out, String name) {
        for (Prediction p : out) {
            if (p.name.equals(name)) {
                return p;
            }
        }
        throw new AssertionError("no case " + name);
    }

    /** Every case of {@code tx-golden.json}. */
    static List<Prediction> predictAll(IoCostTable t) {
        String text = SimFiles.read(new File(SimFiles.testResources(), TxBudgetTest.GOLDEN));
        int window = TxBudgetTest.WINDOW;
        java.util.regex.Matcher m = java.util.regex.Pattern.compile("\"window\"\\s*:\\s*(\\d+)").matcher(text);
        if (m.find()) {
            window = Integer.parseInt(m.group(1));
        }
        Map<String, Map<String, Long>> cases = TxBudgetTest.parse(text);
        List<Prediction> out = new ArrayList<>();
        for (Map.Entry<String, Map<String, Long>> e : cases.entrySet()) {
            double[] perLoop = new double[TxKind.values().length];
            for (TxKind k : TxKind.values()) {
                Long n = e.getValue().get(k.name());
                perLoop[k.ordinal()] = n == null ? 0.0 : n / (double) window;
            }
            Prediction p = predict(e.getKey(), perLoop, t);
            p.perLoop = perLoop;
            out.add(p);
        }
        return out;
    }

    /** One case from its transactions per loop by kind. */
    static Prediction predict(String name, double[] perLoop, IoCostTable t) {
        Prediction p = new Prediction();
        p.name = name;
        double tx50 = 0;
        double tx95 = 0;
        for (TxKind k : TxKind.values()) {
            double n = perLoop[k.ordinal()];
            p.txPerLoop += n;
            tx50 += n * t.costMs(k);
            tx95 += n * t.costP95Ms(k);
        }
        p.p50Ms = Math.max(t.floorMs(), tx50 + t.computeMs());
        p.p95Ms = Math.max(t.floorMs(), tx95 + COMPUTE_P95_MS);
        p.pass = p.p50Ms <= GATE_P50_MS && p.p95Ms <= GATE_P95_MS;
        if (!p.pass) {
            double gap50 = Math.max(0.0, p.p50Ms - GATE_P50_MS);
            double gap95 = Math.max(0.0, p.p95Ms - GATE_P95_MS);
            p.levers = levers(perLoop, t, gap50, gap95);
        }
        return p;
    }

    /** The levers, in order, until their savings close both gaps (or all of them, if they cannot). */
    static String levers(double[] perLoop, IoCostTable t, double gap50, double gap95) {
        double s50 = 0;
        double s95 = 0;
        StringBuilder used = new StringBuilder();
        for (int i = 0; i < LEVERS.length; i++) {
            double[] save = leverSaving(i, perLoop, t);
            s50 += save[0];
            s95 += save[1];
            used.append(used.length() == 0 ? "" : "; ").append(LEVERS[i]);
            if (s50 >= gap50 && s95 >= gap95) {
                return String.format(Locale.ROOT, "levers %s close the gap (p50 %.1f ms, p95 %.1f ms; saving %.1f and"
                        + " %.1f ms)", used, gap50, gap95, s50, s95);
            }
        }
        return String.format(Locale.ROOT, "levers %s do not close the gap (p50 %.1f ms, p95 %.1f ms; saving %.1f and"
                + " %.1f ms): the loop needs a design change", used, gap50, gap95, s50, s95);
    }

    /** One lever's saving per loop, {p50 ms, p95 ms} [est]. */
    static double[] leverSaving(int lever, double[] perLoop, IoCostTable t) {
        double w50 = t.costMs(TxKind.WRITE);
        double w95 = t.costP95Ms(TxKind.WRITE);
        switch (lever) {
            case 0:
                return new double[]{w50, w95};
            case 1:
                return new double[]{2 * w50, 2 * w95};
            case 2: {
                double rev = perLoop[TxKind.I2C_STATUS_POLL.ordinal()] + perLoop[TxKind.I2C_RANGE_READ.ordinal()];
                double imu = 1.0 / 25.0;    // the IMU (two transactions every 25 loops) every 50th loop instead
                return new double[]{rev * t.costMs(TxKind.I2C_STATUS_POLL) + imu * t.costMs(TxKind.I2C_READ),
                        rev * t.costP95Ms(TxKind.I2C_STATUS_POLL) + imu * t.costP95Ms(TxKind.I2C_READ)};
            }
            case 3: {
                double d = Math.max(0.0, t.fineMedianMs(IoCostTable.WRITE_MOTOR_EH)
                        - t.fineMedianMs(IoCostTable.WRITE_MOTOR_CH));
                return new double[]{2 * d, 2 * d};
            }
            default:
                return new double[]{0.0, 0.0};
        }
    }

    static String report(IoCostTable t, List<Prediction> out) {
        return report(t, out, hardness(t, out));
    }

    static String report(IoCostTable t, List<Prediction> out, Hardness h) {
        StringBuilder b = new StringBuilder("LOOP-PERIOD-PREDICTION ").append(h.hard ? "hard" : "report only")
                .append(" (").append(t.source).append("; floor T ").append(t.floorMs()).append(" ms)\n");
        if ((t.measured || t.partly) && !h.middleCaseFine.isEmpty()) {
            b.append("  at the middle case inside measured kinds: ").append(h.middleCaseFine).append('\n');
        }
        if (!h.unmeasuredKinds.isEmpty() && (t.measured || t.partly)) {
            b.append("  used kinds with no measured cost: ").append(h.unmeasuredKinds).append('\n');
        }
        Map<String, String> rows = new LinkedHashMap<>();
        for (Prediction p : out) {
            rows.put(p.name, String.format(Locale.ROOT, "  %-14s %5.2f tx/loop  p50 %5.1f ms  p95 %5.1f ms  %s%s",
                    p.name, p.txPerLoop, p.p50Ms, p.p95Ms, p.pass ? "meets the gate" : "FAILS the gate (20 / 28 ms)",
                    p.levers.isEmpty() ? "" : ": " + p.levers));
        }
        for (String r : rows.values()) {
            b.append(r).append('\n');
        }
        return b.toString();
    }
}
