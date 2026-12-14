package org.firstinspires.ftc.teamcode.logging;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import java.util.Arrays;
import java.util.SplittableRandom;

import org.junit.Test;

/** {@link RecordDelta}: every encoding decodes bit exact, deltas are never larger than a full record. */
public class RecordDeltaTest {
    @Test
    public void randomRecordsRoundTrip() {
        SplittableRandom rng = new SplittableRandom(99);
        byte[] out = new byte[600];
        for (int trial = 0; trial < 5000; trial++) {
            int n = 1 + rng.nextInt(300);
            byte[] prev = new byte[n];
            for (int i = 0; i < n; i++) {
                prev[i] = (byte) rng.nextInt(256);
            }
            byte[] cur = prev.clone();
            int changes = rng.nextInt(n + 1);
            for (int k = 0; k < changes; k++) {
                cur[rng.nextInt(n)] = (byte) rng.nextInt(256);
            }
            int m = RecordDelta.encode(cur, n, prev, n, false, out, 0);
            assertTrue("never larger than full", m <= RecordDelta.maxEncoded(n));
            byte[] base = prev.clone();
            assertEquals(n, RecordDelta.decode(out, m, base, n));
            assertArrayEquals("trial " + trial, cur, base);
        }
    }

    @Test
    public void aLengthChangeOrAKeyFrameIsFull() {
        byte[] cur = {1, 2, 3};
        byte[] out = new byte[8];
        assertEquals(4, RecordDelta.encode(cur, 3, new byte[5], 5, false, out, 0));
        assertEquals(RecordDelta.FULL, out[0]);
        assertEquals(4, RecordDelta.encode(cur, 3, cur.clone(), 3, true, out, 0));
        assertEquals(RecordDelta.FULL, out[0]);
        byte[] rec = new byte[3];
        assertEquals(3, RecordDelta.decode(out, 4, rec, -1));
        assertArrayEquals(cur, rec);
    }

    @Test
    public void aSmallChangeIsSmall() {
        byte[] prev = new byte[200];
        byte[] cur = Arrays.copyOf(prev, 200);
        cur[150] = 7;
        byte[] out = new byte[201];
        int m = RecordDelta.encode(cur, 200, prev, 200, false, out, 0);
        assertEquals(RecordDelta.XOR, out[0]);
        assertEquals("kind, skip 150 (2 bytes), count, one byte", 5, m);
    }

    @Test
    public void aDeltaWithoutABaseIsRefused() {
        byte[] payload = {RecordDelta.XOR, 0, 1, 5};
        assertEquals(-1, RecordDelta.decode(payload, 4, new byte[4], -1));
        assertEquals("runs past the record", -1, RecordDelta.decode(new byte[] {RecordDelta.XOR, 9, 1, 5}, 4, new byte[4], 4));
    }
}
