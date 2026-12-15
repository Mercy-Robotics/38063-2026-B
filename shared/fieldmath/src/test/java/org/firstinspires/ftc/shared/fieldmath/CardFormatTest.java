package org.firstinspires.ftc.shared.fieldmath;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import java.util.Arrays;
import java.util.List;
import java.util.Map;

import org.junit.Test;

/** The card files of M2-PLAN.md 3.4: names, header keys, and the exact column lists. */
public class CardFormatTest {
    @Test
    public void columnsAreThePlanLists() {
        assertEquals("device,type,present,detail", join(CardFormat.columns("FL-00")));
        assertEquals("section,kind,i,ns,note", join(CardFormat.columns("FL-01")));
        assertEquals("mix,variant,loop,tNs,periodNs,gcCountDelta,gcBlockMsDelta,workerNs,pathNs",
                join(CardFormat.columns("FL-02")));
        assertEquals("kernel,run,calls,ns,bytes", join(CardFormat.columns("FL-03")));
        assertEquals("part,turnDps,i,readNs,hubStampNs,captureMs,targetingMs,stalenessMs,frameKey,nTags,id,txDeg,tyDeg,"
                + "valid,measuredDps,offDeg", join(CardFormat.columns("FL-09")));
        assertEquals("pose,hive,hiveState,frame,readNs,frameKey,id,camX,camY,camZ,camRoll,camPitch,camYaw",
                join(CardFormat.columns("FL-10")));
        assertEquals("card,i,tNs,bytes,writeNs,fsyncNs", join(CardFormat.columns("FL-15")));
        assertEquals("step,trial,key,value", join(CardFormat.columns("FL-16")));
        assertEquals("pose,hive,hiveState,dxMm,dyMm,headingDeg", join(CardFormat.FL10_POSES_COLUMNS));
        assertEquals("forwardMm,leftMm,upMm,pitchDeg,rollDeg,yawDeg", join(CardFormat.FL10_CAMERA_COLUMNS));
        assertEquals("hive,hiveState,id,dxMm,dyMm,zMm", join(CardFormat.FL10_TAPE_COLUMNS));
        assertEquals("FL-10_poses.csv", CardFormat.FL10_POSES_FILE);
        assertEquals("FL-10_camera.csv", CardFormat.FL10_CAMERA_FILE);
        assertEquals("FL-10_tape.csv", CardFormat.FL10_TAPE_FILE);
        assertEquals("/sdcard/FIRST/fieldlab/", CardFormat.HUB_DIR);
    }

    @Test
    public void everyCardHasOneTypePerColumn() {
        for (String c : CardFormat.CARDS) {
            assertEquals(c, CardFormat.columns(c).length, CardFormat.types(c).length);
            CsvTable.Writer w = CardFormat.writer(c, 1);
            assertEquals(CardFormat.columns(c).length, w.columnCount());
        }
        assertEquals('d', CardFormat.types("FL-09")[1]);
        assertEquals('s', CardFormat.types("FL-00")[2]);
    }

    @Test
    public void fileNamesAndRuns() {
        assertEquals("FL-01_20270103_2.csv", CardFormat.fileName("FL-01", "20270103", 2));
        assertTrue(CardFormat.matches("FL-01", "FL-01_20270103_2.csv"));
        assertFalse(CardFormat.matches("FL-02", "FL-01_20270103_2.csv"));
        assertFalse(CardFormat.matches("FL-01", "FL-01_2027013_2.csv"));
        assertFalse(CardFormat.matches("FL-10", CardFormat.FL10_POSES_FILE));
        assertEquals("FL-01", CardFormat.cardOf("FL-01_20270103_12.csv"));
        assertEquals("20270103", CardFormat.dateOf("FL-01_20270103_12.csv"));
        assertEquals(12, CardFormat.runOf("FL-01_20270103_12.csv"));
        assertEquals(-1, CardFormat.runOf("notes.txt"));
        assertNull(CardFormat.cardOf("notes.txt"));
        assertEquals(1, CardFormat.nextRun("FL-01", "20270103", new String[0]));
        assertEquals(4, CardFormat.nextRun("FL-01", "20270103", new String[]{"FL-01_20270103_3.csv",
                "FL-01_20270104_9.csv", "FL-02_20270103_7.csv", "FL-01_20270103_1.csv", "x"}));
        for (Object[] bad : new Object[][]{{"FL-99", "20270103", 1}, {"FL-01", "2027-01-03", 1}, {"FL-01", "20270103",
                0}}) {
            try {
                CardFormat.fileName((String) bad[0], (String) bad[1], (Integer) bad[2]);
                fail("should refuse " + Arrays.toString(bad));
            } catch (IllegalArgumentException expected) {
                // ok
            }
        }
    }

    @Test
    public void requiredHeaderKeys() {
        assertEquals(Arrays.asList("card", "method", "fieldlab", "sdk", "hub", "run", "start", "mode"),
                Arrays.asList(CardFormat.REQUIRED_HEADER));
        assertArrayEquals(CardFormat.REQUIRED_HEADER, CardFormat.requiredHeader("FL-01"));
        List<String> fl02 = Arrays.asList(CardFormat.requiredHeader("FL-02"));
        assertTrue(fl02.containsAll(Arrays.asList("mainCgroup", "workerCgroup", "mainPriority", "workerPriority")));
        Map<String, String> h = CsvTable.header("card", "FL-03", "method", "FL-03/1", "fieldlab", "abc", "sdk", "12.0",
                "hub", "x", "run", "1", "start", "t", "mode", "");
        assertEquals(Arrays.asList("mode"), CardFormat.missingHeader("FL-03", h));
        assertEquals(Arrays.asList("mode", "card (is FL-03, expected FL-01)"), CardFormat.missingHeader("FL-01", h));
    }

    @Test(expected = IllegalArgumentException.class)
    public void unknownCard() {
        CardFormat.columns("FL-04");
    }

    private static String join(String[] a) {
        StringBuilder b = new StringBuilder();
        for (String s : a) {
            if (b.length() > 0) {
                b.append(',');
            }
            b.append(s);
        }
        return b.toString();
    }
}
