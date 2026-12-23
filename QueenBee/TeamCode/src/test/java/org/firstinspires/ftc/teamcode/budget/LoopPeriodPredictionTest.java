package org.firstinspires.ftc.teamcode.budget;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.io.File;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

import org.firstinspires.ftc.shared.fieldmath.FieldLabData;
import org.firstinspires.ftc.shared.fieldmath.FieldLabJson;
import org.firstinspires.ftc.shared.fieldmath.FieldLabKeys;
import org.junit.Test;

import org.firstinspires.ftc.teamcode.core.TxKind;
import org.firstinspires.ftc.teamcode.sim.IoCostTable;
import org.firstinspires.ftc.teamcode.sim.IoCostTableTest;
import org.firstinspires.ftc.teamcode.sim.SimFiles;

/**
 * Predicts the hub loop period of each {@code tx-golden.json} case: its transactions per loop times the measured costs, plus
 * the compute time. The gate is p50 20 ms and p95 28 ms; a failing case names the changes that would close the gap.
 * <p>
 * Report only while the costs are estimated. Hard once every transaction kind in use has a measured cost; a used kind with
 * none then fails by name, so the gate never stays soft in silence.
 */
public class LoopPeriodPredictionTest {
    static final double GATE_P50_MS = 20.0;
    static final double GATE_P95_MS = 28.0;
    static final double COMPUTE_P95_MS = 4.0;

    /** Changes in the order to try them, with what each saves per loop [est]. */
    static final String[] LEVERS = {
            "1 one signal for both turret servos (1 write per loop)",
            "2 raise the drive write threshold while Pedro follows (2 writes per loop) [est]",
            "3 pace I2C harder (front REV 2m only while docking; IMU every 50th loop)",
            "4 move every-loop actuators to the Control Hub (2 writes from EH to CH) [est]",
            "5 webcam pipeline only while collecting (hub CPU; not counted here)",
            "6 an asynchronous hardware library (not counted here)"};

    static final class Prediction {
        String name;
        double txPerLoop;
        double p50Ms;
        double p95Ms;
        boolean pass;
        String levers = "";
        double[] perLoop;
    }

    /** Whether the gate is hard on a table. */
    static final class Hardness {
        boolean hard;
        /** Used kinds with no measured fine cost at all. */
        final List<String> unmeasuredKinds = new ArrayList<>();
        /** Costs of used kinds that stay estimated (named in the report). */
        final List<String> middleCaseFine = new ArrayList<>();
    }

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
        assertHardOrReportOnly(IoCostTable.load());
    }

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
            assertTrue(p.name + " p50 <= p95", p.p50Ms <= p.p95Ms);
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
    public void theEstimatedQuietLoopIsPlausible() {
        IoCostTable t = IoCostTable.middleCase();
        Prediction q = byName(predictAll(t), "DRIVING_QUIET");
        assertTrue(q.txPerLoop + " transactions", q.txPerLoop > 5.0 && q.txPerLoop < 7.0);
        assertTrue(q.p50Ms + " ms", q.p50Ms > 12.0 && q.p50Ms < 19.0);
        assertTrue(q.pass);
    }

    static Prediction byName(List<Prediction> out, String name) {
        for (Prediction p : out) {
            if (p.name.equals(name)) {
                return p;
            }
        }
        throw new AssertionError("no case " + name);
    }

    static List<Prediction> predictAll(IoCostTable t) {
        String text = SimFiles.read(new File(SimFiles.testResources(), TxBudgetTest.GOLDEN));
        int window = TxBudgetTest.WINDOW;
        Matcher m = Pattern.compile("\"window\"\\s*:\\s*(\\d+)").matcher(text);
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

    /** The levers, in order, until their savings close both gaps. */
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

    /** {p50 ms, p95 ms} per loop [est]. */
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
        for (Prediction p : out) {
            b.append(String.format(Locale.ROOT, "  %-14s %5.2f tx/loop  p50 %5.1f ms  p95 %5.1f ms  %s%s%n", p.name,
                    p.txPerLoop, p.p50Ms, p.p95Ms, p.pass ? "meets the gate" : "FAILS the gate (20 / 28 ms)",
                    p.levers.isEmpty() ? "" : ": " + p.levers));
        }
        return b.toString();
    }
}
