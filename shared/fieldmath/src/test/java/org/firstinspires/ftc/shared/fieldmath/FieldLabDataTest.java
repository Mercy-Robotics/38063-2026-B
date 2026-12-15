package org.firstinspires.ftc.shared.fieldmath;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import java.io.File;
import java.util.Arrays;

import org.firstinspires.ftc.shared.fieldmath.FieldLabKeys.Cpu;
import org.firstinspires.ftc.shared.fieldmath.FieldLabKeys.Hive;
import org.firstinspires.ftc.shared.fieldmath.FieldLabKeys.Limelight;
import org.firstinspires.ftc.shared.fieldmath.FieldLabKeys.Loop;
import org.firstinspires.ftc.shared.fieldmath.FieldLabKeys.Pinpoint;
import org.firstinspires.ftc.shared.fieldmath.FieldLabKeys.Sd;
import org.firstinspires.ftc.shared.fieldmath.FieldLabKeys.Tx;
import org.junit.Test;

/**
 * The read view (M2-PLAN.md 3.1, 3.3): the real (empty) {@code data/fieldlab.json} reads as empty with no section; the
 * synthetic full fixture reads every M2 section with every key of section 3.3, each distribution valid.
 */
public class FieldLabDataTest {
    @Test
    public void theRealFileIsFoundAndEmpty() throws Exception {
        File f = FieldLabData.find();
        assertNotNull("data/fieldlab.json not found above " + System.getProperty("user.dir"), f);
        FieldLabData d = FieldLabData.load(f);
        assertTrue(d.isEmpty());
        assertTrue(d.sectionNames().isEmpty());
        for (String s : FieldLabKeys.M2_SECTIONS) {
            assertNull(s, d.section(s));
            assertNull(d.source(s));
            assertFalse(d.has(s));
        }
        assertNotNull(d.note());
    }

    @Test
    public void findWalksUpAndReturnsNullWhenAbsent() {
        File f = FieldLabData.find();
        assertNotNull(f);
        assertEquals(f.getAbsoluteFile(), FieldLabData.find(new File(f.getParentFile().getParentFile(), "data"))
                .getAbsoluteFile());
        File root = f.getAbsoluteFile();
        while (root.getParentFile() != null) {
            root = root.getParentFile();
        }
        assertNull(FieldLabData.find(root));
    }

    @Test
    public void theFullFixtureHasEverySectionAndKey() throws Exception {
        FieldLabData d = FieldLabData.parse(FullFixture.resource());
        assertFalse(d.isEmpty());
        assertEquals(Arrays.asList(FieldLabKeys.M2_SECTIONS), d.sectionNames());
        for (int i = 0; i < FieldLabKeys.M2_SECTIONS.length; i++) {
            FieldLabData.Section s = d.section(FieldLabKeys.M2_SECTIONS[i]);
            FieldLabData.Meta m = s.meta();
            assertNotNull(s.path() + " meta", m);
            assertTrue(m.by().matches("[A-Z]{2,3}"));
            assertTrue(m.method().startsWith(FieldLabKeys.M2_SECTION_CARDS[i] + "/"));
            assertEquals("FieldLab " + FieldLabKeys.M2_SECTION_CARDS[i] + " " + FullFixture.DATE, s.source());
            assertTrue(m.samples() > 0);
            assertFalse(m.raw().isEmpty());
            for (String k : FieldLabKeys.Meta.ALL) {
                assertTrue(s.path() + " meta." + k, m.map().containsKey(k));
            }
        }

        FieldLabData.Section tx = d.section(FieldLabKeys.TX_COSTS);
        for (String k : Tx.KINDS) {
            dist(tx, k);
            assertEquals(FieldLabKeys.COST_BIN_MS, tx.dist(k).binWidth, 0);
            assertEquals(FieldLabKeys.COST_BINS, tx.dist(k).binCount());
        }
        assertEquals(2.0, tx.dist(Tx.BULK_CH).p50, 0);
        for (String k : Tx.REV2M_GAPS) {
            dist(tx.child(Tx.REV2M_GET_DISTANCE), k);
        }
        FieldLabData.Section eh = tx.child(Tx.EH_TIMEOUT);
        dist(eh, Tx.EH_BULK);
        dist(eh, Tx.EH_SET_POWER);
        dist(eh, Tx.EH_RECONNECT);
        assertEquals(Boolean.FALSE, eh.bool(Tx.EH_SIDE_THREAD_STALLS_CH));
        assertEquals("txCostsMs.ehTimeout", eh.path());
        assertEquals(tx.source(), eh.source());
        for (String dev : Tx.FAIL_DEVICES) {
            FieldLabData.Section f = tx.child(Tx.I2C_FAIL).child(dev);
            dist(f, Tx.FAIL_MS);
            assertTrue(Arrays.asList(Tx.REPORTED).contains(f.text(Tx.FAIL_REPORTED)));
        }
        assertEquals(Boolean.TRUE, tx.bool(Tx.OVER_CURRENT_BIT_IN_BULK));

        FieldLabData.Section loop = d.section(FieldLabKeys.LOOP_PERIOD);
        for (String mix : Loop.MIXES) {
            for (String v : Loop.VARIANTS) {
                dist(loop.child(mix), v);
                assertEquals(FieldLabKeys.LOOP_BIN_MS, loop.child(mix).dist(v).binWidth, 0);
            }
        }
        assertEquals(loop.child(Loop.EMPTY).dist(Loop.LAPTOP).p50, loop.number(Loop.FLOOR_MS), 0);
        number(loop.child(Loop.SPIKES), Loop.SPIKE_THRESHOLD_MS);
        number(loop.child(Loop.SPIKES), Loop.SPIKE_RATE_PER_LOOP);
        dist(loop.child(Loop.SPIKES), Loop.SPIKE_SIZE_MS);
        dist(loop.child(Loop.GC), Loop.GC_PAUSE_MS);
        number(loop.child(Loop.GC), Loop.GC_OVERRUNS_NEAR);
        dist(loop.child(Loop.WORKER), Loop.WORKER_PLAN_MS);
        dist(loop.child(Loop.WORKER), Loop.WORKER_PATHFINDER_MS);
        assertNotNull(loop.child(Loop.THREADS).text(Loop.MAIN_CGROUP));
        assertNotNull(loop.child(Loop.THREADS).text(Loop.WORKER_CGROUP));
        number(loop.child(Loop.THREADS), Loop.MAIN_PRIORITY);
        number(loop.child(Loop.THREADS), Loop.WORKER_PRIORITY);
        dist(loop.child(Loop.FIRST_TWO_S), Loop.WARM);
        dist(loop.child(Loop.FIRST_TWO_S), Loop.COLD);

        FieldLabData.Section cpu = d.section(FieldLabKeys.CPU_FACTOR);
        for (String k : Cpu.KERNELS) {
            number(cpu.child(Cpu.HUB_NS_PER_CALL), k);
            number(cpu.child(Cpu.SPREAD_PCT), k);
        }
        number(cpu.child(Cpu.K7), Cpu.K7_GRID_BUILD_MS);
        number(cpu.child(Cpu.K7), Cpu.K7_CALL_MS);
        number(cpu.child(Cpu.K7), Cpu.K7_BYTES_PER_CALL);
        number(cpu, Cpu.SURFACE_REBUILD_ESTIMATE_S);

        FieldLabData.Section ll = d.section(FieldLabKeys.LIMELIGHT);
        for (String k : Limelight.LATENCY_PARTS) {
            dist(ll.child(Limelight.LATENCY_MS), k);
        }
        dist(ll, Limelight.CAPTURE_FORM_GAP_MS);
        number(ll.child(Limelight.FPS), Limelight.TAGS1);
        number(ll.child(Limelight.FPS), Limelight.TAGS2);
        number(ll.child(Limelight.FPS), Limelight.TAGS4);
        for (String r : Limelight.TURN_RATES) {
            number(ll.child(Limelight.TURN).child(r), Limelight.DETECT_RATE);
            number(ll.child(Limelight.TURN).child(r), Limelight.BEARING_SIGMA_DEG);
        }

        FieldLabData.Section tags = d.section(FieldLabKeys.HIVE_TAGS);
        int tagCount = 0;
        for (String h : Hive.HIVES) {
            for (String st : Hive.STATES) {
                FieldLabData.Section state = tags.child(h).child(st);
                assertEquals(8, state.keys().size());
                for (String id : state.keys()) {
                    for (String k : Hive.TAG_KEYS) {
                        number(state.child(id), k);
                    }
                    tagCount++;
                }
            }
        }
        assertEquals(32, tagCount);
        assertArrayEquals(new double[]{400, 1200}, tags.child(Hive.ROW_FIT).numbers(Hive.TAG_ROW_UP), 0);
        assertArrayEquals(new double[]{400, 900}, tags.child(Hive.ROW_FIT).numbers(Hive.TAG_ROW_DOWN), 0);
        assertEquals(2, tags.child(Hive.ROW_FIT).numbers(Hive.OFFSET_ALONG).length);
        for (String c : Hive.CELLS) {
            assertEquals(4, tags.child(Hive.ID_ORDER).numbers(c).length);
        }
        dist(tags, Hive.TAPE_CHECK_MM);
        for (String k : Hive.MOUNT_KEYS) {
            number(tags.child(Hive.MOUNT), k);
        }

        FieldLabData.Section sd = d.section(FieldLabKeys.SD_STALL);
        for (String c : Sd.CASES) {
            dist(sd.child(c), Sd.WRITE_MS);
            dist(sd.child(c), Sd.FSYNC_MS);
            number(sd.child(c), Sd.LONGEST_MS);
            number(sd.child(c), Sd.STALLS_PER_MIN);
        }

        FieldLabData.Section pp = d.section(FieldLabKeys.PINPOINT_FACTS);
        assertNotNull(pp.text(Pinpoint.FIRMWARE));
        assertEquals(Boolean.TRUE, pp.bool(Pinpoint.CRC_ON));
        dist(pp, Pinpoint.RESET_MS);
        dist(pp, Pinpoint.RECALIBRATE_MS);
        number(pp.child(Pinpoint.HEADING_AFTER_RECALIBRATE), Pinpoint.KEPT);
        number(pp.child(Pinpoint.HEADING_AFTER_RECALIBRATE), Pinpoint.ZEROED);
        number(pp.child(Pinpoint.WRITE_DURING_CALIBRATING), Pinpoint.KEPT);
        number(pp.child(Pinpoint.WRITE_DURING_CALIBRATING), Pinpoint.DROPPED);
        number(pp.child(Pinpoint.AFTER_POWER_CYCLE), Pinpoint.SETTINGS_KEPT);
        number(pp.child(Pinpoint.AFTER_POWER_CYCLE), Pinpoint.SETTINGS_LOST);
        number(pp, Pinpoint.TURN_DURING_ZERO);
        number(pp.child(Pinpoint.UNPLUG_WITH_CRC), Pinpoint.BAD_READ_FAULT);
        number(pp.child(Pinpoint.UNPLUG_WITH_CRC), Pinpoint.ZERO_POSE);
        number(pp.child(Pinpoint.IMU_DRIFT_DEG), Pinpoint.S30);
        number(pp.child(Pinpoint.IMU_DRIFT_DEG), Pinpoint.S150);
    }

    @Test
    public void absentValuesReadAsNullOrNaN() throws Exception {
        FieldLabData d = FieldLabData.parse(FullFixture.resource());
        FieldLabData.Section tx = d.section(FieldLabKeys.TX_COSTS);
        assertTrue(Double.isNaN(tx.number("noSuchKey")));
        assertTrue("a distribution is not a number", Double.isNaN(tx.number(Tx.BULK_CH)));
        assertNull(tx.dist("noSuchKey"));
        assertNull(tx.dist(Tx.OVER_CURRENT_BIT_IN_BULK));
        assertNull(tx.text(Tx.BULK_CH));
        assertNull(tx.child("noSuchKey"));
        assertNull(tx.bool(Tx.BULK_CH));
        assertNull(tx.numbers(Tx.BULK_CH));
        for (String r : FieldLabKeys.RESERVED_SECTIONS) {
            assertNull(d.section(r));
        }
    }

    @Test
    public void aSectionWithoutMetaStillReads() {
        FieldLabData d = FieldLabData.parse("{\"schema\": 1, \"values\": {\"cpuFactor\": {\"hubNsPerCall\": {\"K1\": 5}}}}");
        FieldLabData.Section s = d.section(FieldLabKeys.CPU_FACTOR);
        assertNull(s.meta());
        assertEquals("FieldLab (no meta)", s.source());
        assertEquals(5, s.child(Cpu.HUB_NS_PER_CALL).number("K1"), 0);
    }

    @Test
    public void wrongShapesAreRefused() {
        String[] bad = {"[]", "{\"schema\": 2, \"values\": {}}", "{\"schema\": 1}", "{\"schema\": 1, \"values\": []}",
                "{\"values\": {}}", "{\"schema\": \"1\", \"values\": {}}"};
        for (String s : bad) {
            try {
                FieldLabData.parse(s);
                fail("should refuse " + s);
            } catch (IllegalArgumentException expected) {
                // ok
            }
        }
    }

    private static void dist(FieldLabData.Section s, String key) {
        assertNotNull(s.path() + " has no section", s);
        Distribution d = s.dist(key);
        assertNotNull(s.path() + "." + key + " is not a distribution", d);
        assertTrue(s.path() + "." + key + " is not valid: " + d, d.isValid());
    }

    private static void number(FieldLabData.Section s, String key) {
        assertNotNull(s);
        assertFalse(s.path() + "." + key + " is not a number", Double.isNaN(s.number(key)));
    }
}
