package org.firstinspires.ftc.teamcode.sim;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import org.firstinspires.ftc.shared.fieldmath.Distribution;
import org.firstinspires.ftc.shared.fieldmath.FieldLabData;
import org.firstinspires.ftc.shared.fieldmath.FieldLabJson;
import org.firstinspires.ftc.shared.fieldmath.FieldLabKeys;
import org.firstinspires.ftc.teamcode.core.TxKind;
import org.firstinspires.ftc.teamcode.logging.LogTestFiles;
import org.junit.Test;

import java.io.File;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.LinkedHashMap;
import java.util.Map;

/**
 * {@link IoCostTable} on the real {@code data/fieldlab.json} and on SIM's fixtures (M2-PLAN.md 1.1 and 6): the empty
 * file gives the ARCHITECTURE.md 5.7 middle case and "estimated costs"; a filled fixture gives the measured cost per
 * kind through the G4 mixtures; a partial fixture gives "partly measured costs (k of 8 kinds)"; the real file's state
 * and the table's flag agree.
 *
 * <p>{@link Fixtures} derives SIM's fixtures in {@code src/test/resources/fieldlab/} from SHARED's
 * {@code full-fixture.json} (synthetic numbers only), so no hand-typed copy can drift: {@link
 * #fixturesAreDerivedFromTheSharedFullFixture} fails when a committed fixture differs from its derivation (rewrite
 * with {@code -PupdateGolden=fieldlab}).
 */
public class IoCostTableTest {

    @Test
    public void middleCaseIsArchitecture57() {
        IoCostTable t = IoCostTable.middleCase();
        assertFalse(t.measured);
        assertFalse(t.partly);
        assertTrue(t.source, t.source.startsWith("estimated costs"));
        assertEquals(2.5, t.costMs(TxKind.BULK), 0.0);
        assertEquals(1.0, t.costMs(TxKind.WRITE), 0.0);
        assertEquals(3.0, t.costMs(TxKind.I2C_READ), 0.0);
        assertEquals(3.0, t.costMs(TxKind.I2C_STATUS_POLL), 0.0);
        assertEquals(3.0, t.costMs(TxKind.I2C_RANGE_READ), 0.0);
        assertEquals(6.0, t.costMs(TxKind.SLOW_WRITE), 0.0);
        assertEquals(2.5, t.costMs(TxKind.EH_PROBE), 0.0);
        assertEquals(3.0, t.costMs(TxKind.CURRENT_READ), 0.0);
        assertEquals(3.6, t.computeMs(), 0.0);
        assertEquals(100.0, t.ehTimeoutMs(), 0.0);
        assertFalse(t.ehTimeoutMeasured());
        assertFalse(t.floorMeasured());
        assertFalse(t.spikesMeasured());
        assertEquals(0.0, t.floorMs(), 0.0);
        assertEquals(SimTiming.SPIKE_RATE, t.spikeRate(), 0.0);
        assertEquals("no histogram [est]", t.loopSource);
        for (TxKind k : TxKind.values()) {
            assertFalse(k.name(), t.kindMeasured(k));
        }
    }

    @Test
    public void emptyFileGivesTheMiddleCase() {
        String empty = "{\n  \"schema\": 1,\n  \"note\": \"synthetic\",\n  \"values\": {}\n}\n";
        IoCostTable t = IoCostTable.of(FieldLabData.parse(empty));
        assertEquals(IoCostTable.middleCase().source, t.source);
        assertFalse(t.measured);
        assertFalse(t.partly);
        for (TxKind k : TxKind.values()) {
            assertEquals(IoCostTable.middleCase().costMs(k), t.costMs(k), 0.0);
        }
    }

    @Test
    public void theRealFileAndTheTableAgree() throws IOException {
        File f = FieldLabData.find();
        assertNotNull("data/fieldlab.json is found from the test's working folder", f);
        FieldLabData data = FieldLabData.load(f);
        IoCostTable t = IoCostTable.load();
        FieldLabData.Section tx = data.section(FieldLabKeys.TX_COSTS);
        int present = 0;
        for (String k : IoCostTable.FINE_KEYS) {
            Distribution d = tx == null ? null : tx.dist(k);
            present += d != null && d.isValid() ? 1 : 0;
        }
        System.out.println("IO-COST-TABLE real file: " + (data.isEmpty() ? "empty" : data.sectionNames()) + "; "
                + t.source + "; loop: " + t.loopSource);
        if (present == 0) {
            assertFalse(t.measured);
            assertFalse(t.partly);
            assertTrue(t.source, t.source.startsWith("estimated costs"));
        } else if (present == IoCostTable.FINE_COUNT) {
            assertTrue(t.source, t.measured);
            assertTrue(t.source, t.source.startsWith("measured costs (FieldLab FL-01"));
        } else {
            assertTrue(t.source, t.partly || t.measured);
        }
        if (data.isEmpty()) {
            assertEquals("the empty file is the middle case", IoCostTable.middleCase().source, t.source);
            assertEquals("no histogram [est]", t.loopSource);
        }
    }

    @Test
    public void fullFixtureGivesMeasuredCostsThroughTheMixtures() {
        FieldLabData data = Fixtures.data(Fixtures.CONSISTENT);
        IoCostTable t = IoCostTable.of(data);
        assertTrue(t.source, t.measured);
        assertFalse(t.partly);
        FieldLabData.Section tx = data.section(FieldLabKeys.TX_COSTS);
        assertEquals("measured costs (" + tx.source() + ")", t.source);
        assertTrue(t.source, t.source.startsWith("measured costs (FieldLab FL-01 "));
        assertEquals(TxKind.values().length, t.kindsMeasured());
        double[] p50 = new double[IoCostTable.FINE_COUNT];
        for (int f = 0; f < p50.length; f++) {
            assertTrue(IoCostTable.FINE_KEYS[f], t.fineMeasured(f));
            p50[f] = tx.dist(IoCostTable.FINE_KEYS[f]).p50;
            assertEquals(p50[f], t.fineMedianMs(f), 0.0);
        }
        // G4: the fixed mixtures.
        assertEquals((p50[IoCostTable.BULK_CH] + p50[IoCostTable.BULK_EH]) / 2, t.costMs(TxKind.BULK), 1e-12);
        assertEquals((p50[IoCostTable.WRITE_MOTOR_CH] + p50[IoCostTable.WRITE_MOTOR_EH] + p50[IoCostTable.WRITE_SERVO]
                + p50[IoCostTable.WRITE_CR_SERVO]) / 4, t.costMs(TxKind.WRITE), 1e-12);
        assertEquals((p50[IoCostTable.I2C_PINPOINT] + p50[IoCostTable.I2C_IMU] + p50[IoCostTable.I2C_COLOR_V3]
                + p50[IoCostTable.BATTERY_READ]) / 4, t.costMs(TxKind.I2C_READ), 1e-12);
        assertEquals(p50[IoCostTable.I2C_REV2M_STATUS], t.costMs(TxKind.I2C_STATUS_POLL), 0.0);
        assertEquals(p50[IoCostTable.I2C_REV2M_RANGE], t.costMs(TxKind.I2C_RANGE_READ), 0.0);
        assertEquals(p50[IoCostTable.MODE_CHANGE], t.costMs(TxKind.SLOW_WRITE), 0.0);
        assertEquals(p50[IoCostTable.BULK_EH], t.costMs(TxKind.EH_PROBE), 0.0);
        assertEquals(p50[IoCostTable.CURRENT_READ], t.costMs(TxKind.CURRENT_READ), 0.0);
        // G23: the EH timeout; FL-02: the floor and the spike process.
        FieldLabData.Section eh = tx.child(FieldLabKeys.Tx.EH_TIMEOUT);
        if (eh != null && (eh.dist(FieldLabKeys.Tx.EH_BULK) != null
                || !Double.isNaN(eh.number(FieldLabKeys.Tx.EH_BULK)))) {
            assertTrue(t.ehTimeoutMeasured());
        }
        FieldLabData.Section loop = data.section(FieldLabKeys.LOOP_PERIOD);
        assertEquals(loop.number(FieldLabKeys.Loop.FLOOR_MS), t.floorMs(), 0.0);
        assertTrue(t.floorMeasured());
        assertTrue(t.spikesMeasured());
        assertEquals(loop.child(FieldLabKeys.Loop.SPIKES).number(FieldLabKeys.Loop.SPIKE_RATE_PER_LOOP), t.spikeRate(),
                0.0);
        assertNotNull(t.quietPeriods());
        assertTrue(t.loopSource, t.loopSource.startsWith("measured loop periods (FieldLab FL-02"));
    }

    @Test
    public void partialFixtureIsPartlyMeasuredAndKeepsTheMiddleCaseElsewhere() {
        IoCostTable t = IoCostTable.of(Fixtures.data(Fixtures.PARTIAL));
        assertFalse(t.measured);
        assertTrue(t.partly);
        assertEquals("partly measured costs (3 of 8 kinds)", t.source);
        assertTrue(t.kindFullyMeasured(TxKind.BULK));
        assertTrue(t.kindFullyMeasured(TxKind.EH_PROBE));
        assertTrue(t.kindFullyMeasured(TxKind.I2C_STATUS_POLL));
        // WRITE has one measured fine kind of four: drawn from the mixture, the other three at the middle case.
        assertTrue(t.kindMeasured(TxKind.WRITE));
        assertFalse(t.kindFullyMeasured(TxKind.WRITE));
        IoCostTable mid = IoCostTable.middleCase();
        double w = t.fineMedianMs(IoCostTable.WRITE_MOTOR_CH);
        assertEquals((w + 3 * IoCostTable.WRITE_MS) / 4, t.costMs(TxKind.WRITE), 1e-12);
        for (TxKind k : new TxKind[]{TxKind.I2C_READ, TxKind.I2C_RANGE_READ, TxKind.SLOW_WRITE, TxKind.CURRENT_READ}) {
            assertFalse(k.name(), t.kindMeasured(k));
            assertEquals(k.name(), mid.costMs(k), t.costMs(k), 0.0);
        }
        assertFalse("no loopPeriodMs in the partial fixture", t.floorMeasured());
        assertEquals("no histogram [est]", t.loopSource);
    }

    @Test
    public void fixturesAreDerivedFromTheSharedFullFixture() throws IOException {
        boolean update = LogTestFiles.updateGolden("fieldlab");
        StringBuilder stale = new StringBuilder();
        for (String name : Fixtures.ALL) {
            String want = Fixtures.derive(name);
            File f = Fixtures.file(name);
            if (update) {
                f.getParentFile().mkdirs();
                Files.write(f.toPath(), want.getBytes(StandardCharsets.UTF_8));
                continue;
            }
            if (!f.isFile() || !SimFiles.read(f).equals(want)) {
                stale.append(' ').append(name);
            }
        }
        if (stale.length() > 0) {
            fail("SIM fixtures differ from their derivation from full-fixture.json:" + stale
                    + " (regenerate with -PupdateGolden=fieldlab)");
        }
    }

    /**
     * SIM's fixtures (M2-PLAN.md 6), derived from SHARED's {@code full-fixture.json}: synthetic numbers only, never a
     * team measurement. Each derived file keeps the full fixture's {@code schema}, a note of its own, and only the
     * sections SIM reads.
     */
    public static final class Fixtures {
        /** Every M2 cost and loop section, with the QUIET histogram made consistent with the costs by the sampler. */
        public static final String CONSISTENT = "sim-consistent.json";
        /** {@link #CONSISTENT} with every {@code txCostsMs} cost doubled (the loop histogram unchanged). */
        public static final String DOUBLED = "sim-doubled-costs.json";
        /** Only {@code bulkCH}, {@code bulkEH}, {@code i2cRev2mStatus}, {@code writeMotorCH}: 3 whole kinds of 8. */
        public static final String PARTIAL = "sim-partial.json";
        public static final String[] ALL = {CONSISTENT, DOUBLED, PARTIAL};
        /** The seed the consistent QUIET histogram is made with (checks use another seed). */
        public static final long DERIVE_SEED = 271828L;
        static final String[] PARTIAL_KEYS = {FieldLabKeys.Tx.BULK_CH, FieldLabKeys.Tx.BULK_EH,
                FieldLabKeys.Tx.I2C_REV2M_STATUS, FieldLabKeys.Tx.WRITE_MOTOR_CH};
        /** Quantile points used to re-bin a doubled distribution on the cost bins. */
        static final int REBIN_POINTS = 20000;

        private Fixtures() {
        }

        /** SHARED's synthetic full fixture. */
        public static File fullFixture() {
            return new File(SimFiles.projectRoot().getParentFile(),
                    "shared/fieldmath/src/test/resources/fieldlab/full-fixture.json");
        }

        /** A SIM fixture file under {@code TeamCode/src/test/resources/fieldlab/}. */
        public static File file(String name) {
            return new File(new File(SimFiles.testResources(), "fieldlab"), name);
        }

        /** A committed SIM fixture, parsed. */
        public static FieldLabData data(String name) {
            return FieldLabData.parse(SimFiles.read(file(name)));
        }

        /** The text a fixture must hold. */
        @SuppressWarnings("unchecked")
        public static String derive(String name) {
            Map<String, Object> full = (Map<String, Object>) FieldLabJson.parse(SimFiles.read(fullFixture()));
            Map<String, Object> values = (Map<String, Object>) full.get(FieldLabKeys.VALUES);
            Map<String, Object> out = new LinkedHashMap<>();
            out.put(FieldLabKeys.SCHEMA, full.get(FieldLabKeys.SCHEMA));
            out.put(FieldLabKeys.NOTE, "Synthetic SIM fixture derived by IoCostTableTest.Fixtures from SHARED's"
                    + " full-fixture.json (" + name + "); not a team measurement.");
            Map<String, Object> v = new LinkedHashMap<>();
            out.put(FieldLabKeys.VALUES, v);
            Map<String, Object> tx = (Map<String, Object>) values.get(FieldLabKeys.TX_COSTS);
            switch (name) {
                case PARTIAL: {
                    Map<String, Object> part = new LinkedHashMap<>();
                    part.put(FieldLabKeys.Meta.KEY, tx.get(FieldLabKeys.Meta.KEY));
                    for (String k : PARTIAL_KEYS) {
                        part.put(k, tx.get(k));
                    }
                    v.put(FieldLabKeys.TX_COSTS, part);
                    break;
                }
                case CONSISTENT:
                case DOUBLED: {
                    v.put(FieldLabKeys.TX_COSTS, tx);
                    Map<String, Object> loop = (Map<String, Object>) values.get(FieldLabKeys.LOOP_PERIOD);
                    v.put(FieldLabKeys.LOOP_PERIOD, loop);
                    v.put(FieldLabKeys.CPU_FACTOR, values.get(FieldLabKeys.CPU_FACTOR));
                    // The QUIET histogram the sampler predicts from these costs, floor, and spikes.
                    IoCostTable t = IoCostTable.of(FieldLabData.parse(FieldLabJson.write(out) + "\n"));
                    Distribution quiet = LoopPeriodSampler.simulate(t, LoopPeriodSampler.QUIET, DERIVE_SEED,
                            LoopPeriodSampler.LOOPS);
                    Map<String, Object> q = new LinkedHashMap<>();
                    for (String variant : FieldLabKeys.Loop.VARIANTS) {
                        q.put(variant, quiet.toJson());
                    }
                    loop.put(FieldLabKeys.Loop.QUIET, q);
                    if (DOUBLED.equals(name)) {
                        Map<String, Object> doubled = new LinkedHashMap<>(tx);
                        for (String k : IoCostTable.FINE_KEYS) {
                            if (Distribution.isDistributionJson(doubled.get(k))) {
                                doubled.put(k, scaled(Distribution.fromJson(doubled.get(k)), 2.0).toJson());
                            }
                        }
                        v.put(FieldLabKeys.TX_COSTS, doubled);
                    }
                    break;
                }
                default:
                    throw new IllegalArgumentException(name);
            }
            return FieldLabJson.write(out) + "\n";
        }

        /** A distribution with every value times {@code k}, re-binned on the cost bins (0.1 ms, 200). */
        static Distribution scaled(Distribution d, double k) {
            double[] s = new double[REBIN_POINTS];
            for (int i = 0; i < s.length; i++) {
                s[i] = k * d.sample((i + 0.5) / s.length);
            }
            return Distribution.fromSamples(s, FieldLabKeys.COST_BIN_MS, FieldLabKeys.COST_BINS);
        }
    }
}
