package org.firstinspires.ftc.teamcode.shot;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

import java.io.ByteArrayInputStream;
import java.io.IOException;
import java.util.Arrays;

import org.firstinspires.ftc.teamcode.core.Alerts;
import org.firstinspires.ftc.teamcode.logging.AllocMeter;
import org.junit.Assume;
import org.junit.Test;

/**
 * M4 plan 1.1 ({@code ShotSurfaceLoaderTest}; SHOT-PHYSICS.md 8.3 and 14): write then read is bit-identical; the sizes
 * (about 1.44 MB per HIVE piece; the lob grid of CORE's 25 mm range step is about 14 KB, see the handoff); a bad magic,
 * version, CRC, hash, size, or a short file is refused with the ERROR alert and gives no surface (MANUAL preset only,
 * G20); the data is one {@code float[]} (no boxing).
 */
public class ShotSurfaceLoaderTest {
    private static byte[] bytes(ShotSurface s) {
        try {
            return ShotSurfaceFile.toBytes(s);
        } catch (IOException e) {
            throw new AssertionError(e);
        }
    }

    private static ShotSurface load(ShotSurfaceLoader loader, byte[] file, int piece) {
        return loader.load(new ByteArrayInputStream(file), ShotFixtures.ball(piece), ShotFixtures.air(), "test.bin");
    }

    private static void assertBitIdentical(float[] a, float[] b) {
        assertEquals(a.length, b.length);
        for (int i = 0; i < a.length; i++) {
            if (Float.floatToRawIntBits(a[i]) != Float.floatToRawIntBits(b[i])) {
                throw new AssertionError("float " + i + " differs: " + a[i] + " vs " + b[i]);
            }
        }
    }

    @Test
    public void writeThenReadIsBitIdentical() {
        for (int piece = 0; piece < 2; piece++) {
            ShotSurface s = ShotFixtures.coarse(piece);
            byte[] file = bytes(s);
            ShotSurfaceLoader loader = new ShotSurfaceLoader(new Alerts());
            ShotSurface back = load(loader, file, piece);
            assertNotNull(loader.lastError(), back);
            assertBitIdentical(s.data(), back.data());
            assertArrayEquals(s.inputHashBytes(), back.inputHashBytes());
            assertArrayEquals(s.inputBlock(), back.inputBlock(), 0.0);
            assertEquals(s.contentCrc(), back.contentCrc());
            assertEquals(s.piece(), back.piece());
            assertTrue(s.grid().sameAs(back.grid()));
            assertArrayEquals("a second write is byte for byte the first", file, bytes(back));
            assertTrue("NaN cells survive", back.feasibleCells() < back.grid().cells());
            assertEquals(s.feasibleCells(), back.feasibleCells());
        }
    }

    @Test
    public void theHeaderLayoutIsTheDocumentedOne() throws IOException {
        ShotSurface s = ShotFixtures.coarse(ShotParams.NECTAR);
        byte[] f = bytes(s);
        assertEquals("QBSHOT1", ShotSurfaceFile.magicText());
        assertArrayEquals(ShotSurfaceFile.magic(), Arrays.copyOf(f, ShotSurfaceFile.MAGIC_BYTES));
        assertEquals(ShotSurfaceFile.FORMAT_VERSION, ShotSurfaceFile.getInt(f, 8));
        assertEquals(ShotSurfaceFile.BUILDER_VERSION, ShotSurfaceFile.getInt(f, 12));
        assertEquals(ShotParams.NECTAR, ShotSurfaceFile.getInt(f, 16));
        assertEquals(s.grid().rStartM, Double.longBitsToDouble(ShotSurfaceFile.getLong(f, 20)), 0.0);
        assertEquals(s.grid().rCount, ShotSurfaceFile.getInt(f, 36));
        assertEquals(s.grid().thetaCount, ShotSurfaceFile.getInt(f, 76));
        assertEquals(ShotSurface.BLOCK_SIZE, ShotSurfaceFile.getInt(f, 80));
        int hashAt = ShotSurfaceFile.FIXED_HEADER_BYTES + 8 * ShotSurface.BLOCK_SIZE;
        assertArrayEquals(s.inputHashBytes(), Arrays.copyOfRange(f, hashAt, hashAt + 32));
        assertEquals(s.contentCrc(), ShotSurfaceFile.getInt(f, hashAt + 32));
        assertEquals(s.data().length, ShotSurfaceFile.getInt(f, hashAt + 36));
        int dataAt = hashAt + 40;
        assertEquals(Float.floatToRawIntBits(s.data()[0]), ShotSurfaceFile.getInt(f, dataAt));
        assertEquals("little-endian, [thetaG][dz][R][field]", Float.floatToRawIntBits(s.cell(1, 0, 0, 0)),
                ShotSurfaceFile.getInt(f, dataAt + 4 * s.grid().dzCount * s.grid().rCount * ShotSurface.FIELDS));
        assertEquals(f.length, ShotSurfaceFile.sizeBytes(s));
    }

    @Test
    public void sizesPerPieceAndForTheLob() {
        long header = ShotSurfaceFile.FIXED_HEADER_BYTES + 8L * ShotSurface.BLOCK_SIZE + 32 + 8;
        long hive = header + 24L * SurfaceGrid.hive().cells();
        assertEquals(60_137, SurfaceGrid.hive().cells());
        assertTrue("about 1.44 MB per piece: " + hive, hive > 1_440_000 && hive < 1_450_000);
        long lob = header + 24L * SurfaceGrid.lob().cells();
        assertTrue("the lob is a small file (about 14 KB with the 25 mm range step): " + lob, lob < 16 * 1024);
        // the built HIVE surface writes exactly that many bytes
        assertEquals(hive, bytes(ShotFixtures.hive(ShotParams.POLLEN)).length);
        assertEquals(lob, bytes(ShotFixtures.lob()).length);
        assertTrue(hive < ShotSurfaceWriter.MAX_ASSET_BYTES);
    }

    @Test
    public void oneFloatArrayAndNoBoxing() {
        ShotSurface s = ShotFixtures.hive(ShotParams.NECTAR);
        final byte[] file = bytes(s);
        final ShotSurfaceLoader loader = new ShotSurfaceLoader(new Alerts());
        final ShotSurface[] out = new ShotSurface[1];
        AllocMeter meter = AllocMeter.create();
        Runnable work = () -> out[0] = load(loader, file, ShotParams.NECTAR);
        work.run();
        assertNotNull(out[0]);
        assertEquals(s.grid().cells() * ShotSurface.FIELDS, out[0].data().length);
        Assume.assumeTrue("this JVM cannot report per-thread allocation", meter != null);
        long bytes = meter.measure(work);
        long floats = 4L * s.data().length;
        // the one float[] plus small buffers; a boxed Float per value would be about 4 times the data
        assertTrue("load allocated " + bytes + " bytes for " + floats + " bytes of floats",
                bytes < floats + 512 * 1024);
    }

    @Test
    public void aBadMagicIsRefusedWithAnAlertAndNoSurface() {
        byte[] f = bytes(ShotFixtures.coarse(ShotParams.POLLEN));
        f[0] = 'X';
        assertRefused(f, "bad magic");
    }

    @Test
    public void aBadFormatVersionIsRefused() {
        byte[] f = bytes(ShotFixtures.coarse(ShotParams.POLLEN));
        f[8] = 9;
        assertRefused(f, "format version");
    }

    @Test
    public void aBadBuilderVersionIsRefused() {
        byte[] f = bytes(ShotFixtures.coarse(ShotParams.POLLEN));
        f[12] = 9;
        assertRefused(f, "builder version");
    }

    @Test
    public void aBadCrcIsRefused() {
        byte[] f = bytes(ShotFixtures.coarse(ShotParams.POLLEN));
        f[f.length - 7] ^= 0x10; // one data bit
        assertRefused(f, "contentCrc");
        byte[] g = bytes(ShotFixtures.coarse(ShotParams.POLLEN));
        int crcAt = ShotSurfaceFile.FIXED_HEADER_BYTES + 8 * ShotSurface.BLOCK_SIZE + 32;
        g[crcAt] ^= 1; // the stored CRC itself
        assertRefused(g, "contentCrc");
    }

    @Test
    public void anEditedInputValueWithoutItsHashIsRefused() {
        byte[] f = bytes(ShotFixtures.coarse(ShotParams.POLLEN));
        int cdAt = ShotSurfaceFile.FIXED_HEADER_BYTES + 8 * ShotSurface.B_CD;
        f[cdAt] ^= 1;
        assertRefused(f, "inputHash");
    }

    @Test
    public void wrongSizesAndShortFilesAreRefused() {
        byte[] f = bytes(ShotFixtures.coarse(ShotParams.POLLEN));
        assertRefused(Arrays.copyOf(f, f.length - 4), "ends inside");
        assertRefused(Arrays.copyOf(f, 40), "ends inside");
        assertRefused(Arrays.copyOf(f, f.length + 1), "bytes after");
        byte[] g = f.clone();
        g[80] = 3; // block length
        assertRefused(g, "input block of");
        byte[] h = f.clone();
        int countAt = ShotSurfaceFile.FIXED_HEADER_BYTES + 8 * ShotSurface.BLOCK_SIZE + 36;
        h[countAt] ^= 4; // float count
        assertRefused(h, "floats");
        byte[] k = f.clone();
        k[36] ^= 1; // the header's R count no longer matches the block
        assertRefused(k, "grids differ");
    }

    @Test
    public void aFileForTheOtherPieceIsRefused() {
        byte[] f = bytes(ShotFixtures.coarse(ShotParams.POLLEN));
        ShotSurfaceLoader loader = new ShotSurfaceLoader(new Alerts());
        assertNull(load(loader, f, ShotParams.NECTAR));
        assertTrue(loader.lastError(), loader.lastError().contains("piece"));
    }

    @Test
    public void aGoodLoadRaisesNothing() {
        Alerts alerts = new Alerts();
        ShotSurfaceLoader loader = new ShotSurfaceLoader(alerts);
        assertNotNull(load(loader, bytes(ShotFixtures.coarse(ShotParams.POLLEN)), ShotParams.POLLEN));
        assertFalse(alerts.isActive(loader.loadFailedAlert()));
        assertNull(loader.lastError());
        assertEquals(0, alerts.activeCount());
    }

    private static void assertRefused(byte[] file, String why) {
        Alerts alerts = new Alerts();
        ShotSurfaceLoader loader = new ShotSurfaceLoader(alerts);
        ShotSurface s = load(loader, file, ShotParams.POLLEN);
        assertNull("refused: " + why, s);
        int id = loader.loadFailedAlert();
        assertSame(alerts.find(ShotSurfaceLoader.LOAD_FAILED), id);
        assertTrue(alerts.isActive(id));
        assertEquals(Alerts.Level.ERROR, alerts.level(id));
        assertTrue(alerts.detail(id), alerts.detail(id).startsWith(ShotSurfaceLoader.LOAD_FAILED_TEXT));
        assertNotNull(loader.lastError());
        assertTrue("'" + loader.lastError() + "' names " + why, loader.lastError().contains(why));
    }
}
