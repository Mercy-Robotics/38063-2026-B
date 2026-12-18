package org.firstinspires.ftc.teamcode.logging;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Rule;
import org.junit.Test;
import org.junit.rules.TemporaryFolder;

import java.io.ByteArrayOutputStream;
import java.io.File;
import java.io.IOException;
import java.nio.file.Files;
import java.util.ArrayList;
import java.util.List;
import java.util.TimeZone;

/**
 * {@code LogFolderTest} (docs/SIM-VIEW.md 6, the disk cap): the oldest Queen Bee logs go first until the folder is under
 * its byte cap and its file count; the file being written and every other file in the folder are never touched; and the
 * cap runs once on the writer thread before the first write, where a failure never stops the log.
 */
public class LogFolderTest {
    private static final TimeZone UTC = TimeZone.getTimeZone("UTC");

    @Rule
    public final TemporaryFolder tmp = new TemporaryFolder();

    private File log(File dir, String name, int bytes, long mtime) throws IOException {
        File f = new File(dir, name);
        Files.write(f.toPath(), new byte[bytes]);
        assertTrue(f.setLastModified(mtime));
        return f;
    }

    @Test
    public void oldestGoFirstUntilUnderTheCap() throws IOException {
        File dir = tmp.newFolder("logs");
        long t = 1_800_000_000_000L;
        List<File> logs = new ArrayList<>();
        for (int i = 0; i < 10; i++) {
            logs.add(log(dir, String.format("qb-20261215-%06d-teleop.wpilog", 100000 + i), 1000, t + i * 60_000L));
        }
        File other = log(dir, "robotControllerLog.txt", 50_000, t - 1);
        File notOurs = log(dir, "match-1.wpilog", 50_000, t - 1);
        File current = logs.get(0); // oldest by time, but the one being written (a wrong clock, say)
        LogFolder.Result r = LogFolder.prune(dir, current.getName(), 6500, 1000, UTC);
        assertEquals(4, r.deleted);
        assertEquals(4000, r.bytesDeleted);
        assertEquals(6, r.filesLeft);
        assertEquals(6000, r.bytesLeft);
        assertTrue("never the file being written", current.exists());
        for (int i = 1; i <= 4; i++) {
            assertFalse(logs.get(i).getName(), logs.get(i).exists());
        }
        for (int i = 5; i < 10; i++) {
            assertTrue(logs.get(i).getName(), logs.get(i).exists());
        }
        assertTrue("other files stay", other.exists() && notOurs.exists());
    }

    @Test
    public void theNameTimeOrdersNotTheModificationTime() throws IOException {
        File dir = tmp.newFolder("logs");
        long t = 1_800_000_000_000L;
        // copied or touched files: the newest names have the oldest modification times
        File oldName = log(dir, "qb-20261215-090000-auto.wpilog", 100, t + 3_000_000L);
        File midName = log(dir, "qb-20261215-100000-teleop.wpilog", 100, t + 2_000_000L);
        File newName = log(dir, "qb-20261215-110000-auto.wpilog", 100, t + 1_000_000L);
        File numbered = log(dir, "qb-teleop-0001.wpilog", 100, 1_700_000_000_000L); // no name time: its mtime counts
        LogFolder.Result r = LogFolder.prune(dir, "x", 200, 100, UTC);
        assertEquals(2, r.deleted);
        assertFalse(numbered.exists());
        assertFalse("the oldest name goes first", oldName.exists());
        assertTrue(midName.exists() && newName.exists());
    }

    @Test
    public void theFileCountCapsToo() throws IOException {
        File dir = tmp.newFolder("logs");
        long t = 1_800_000_000_000L;
        for (int i = 0; i < 8; i++) {
            log(dir, "qb-teleop-000" + i + ".wpilog", 10, t + i * 1000L); // the older numbered names count as ours
        }
        LogFolder.Result r = LogFolder.prune(dir, "qb-20261215-120000-auto.wpilog", Long.MAX_VALUE, 5, UTC);
        assertEquals(3, r.deleted);
        assertEquals(5, r.filesLeft);
        assertFalse(new File(dir, "qb-teleop-0000.wpilog").exists());
        assertTrue(new File(dir, "qb-teleop-0007.wpilog").exists());
    }

    @Test
    public void underTheCapAndMissingFoldersDoNothing() throws IOException {
        File dir = tmp.newFolder("logs");
        log(dir, "qb-20261215-120000-auto.wpilog", 100, 1_800_000_000_000L);
        assertEquals(0, LogFolder.prune(dir, "x", 1000, 10, UTC).deleted);
        assertEquals(0, LogFolder.prune(new File(dir, "missing"), "x", 0, 0, UTC).deleted);
        assertEquals(0, LogFolder.prune(null, "x", 0, 0, UTC).deleted);
    }

    @Test
    public void housekeepingRunsOnceOnTheWriterBeforeTheFirstWrite() {
        ByteRing ring = new ByteRing(1024);
        ByteArrayOutputStream out = new ByteArrayOutputStream();
        int[] runs = new int[1];
        long[] bytesAtRun = {-1};
        LogWriterThread w = new LogWriterThread(ring, new LogWriterThread.Sink() {
            @Override
            public void write(byte[] b, int off, int n) {
                out.write(b, off, n);
            }

            @Override
            public void sync() {
            }

            @Override
            public void close() {
            }
        }, null, () -> 0L, 0.25);
        w.housekeeping(() -> {
            runs[0]++;
            bytesAtRun[0] = out.size();
            throw new IllegalStateException("a delete the file system refused");
        });
        assertTrue(ring.offer(new byte[] {1, 2, 3}, 0, 3));
        w.pump();
        w.pump();
        assertEquals(1, runs[0]);
        assertEquals("before the first write", 0, bytesAtRun[0]);
        assertTrue(w.housekeepingFailed());
        assertFalse("the log keeps going", w.failed());
        assertEquals(3, out.size());
    }
}
