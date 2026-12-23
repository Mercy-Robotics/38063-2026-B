package org.firstinspires.ftc.teamcode.shot;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import java.io.BufferedOutputStream;
import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.io.OutputStream;
import java.util.Locale;

import org.junit.Assume;
import org.junit.Test;

/**
 * Run by {@code gradlew :TeamCode:buildShotSurface}: rebuilds the committed surface assets from the committed inputs.
 * Each file is written to a temporary name and read back before it replaces the asset.
 */
public class ShotSurfaceWriter {
    /** Relative to the TeamCode module, the unit tests' working directory. */
    public static final String ASSET_ROOT = "src/main/assets/" + ShotSurfaceFile.ASSET_DIR;
    /** The per-file limit of tools/guards/check_public.py. */
    public static final long MAX_ASSET_BYTES = 5L * 1024 * 1024;

    public static boolean enabled() {
        return "true".equalsIgnoreCase(System.getProperty("qb.writeShotSurface", "false"));
    }

    public static File assetFile(int slot) {
        return new File(ASSET_ROOT, ShotSurfaceFile.assetName(slot));
    }

    /** The one definition of the committed inputs (no build). */
    public static double[] committedBlock(int slot) {
        int piece = ShotSurfaceRebuild.slotPiece(slot);
        return ShotSurface.inputBlock(piece, ShotFixtures.ball(piece), ShotFixtures.air(), ShotFixtures.spinRatio(piece),
                ShotFixtures.BUILD_STEP_S, ShotSurfaceRebuild.slotGrid(slot));
    }

    public static ShotSurface committedSurface(int slot) {
        switch (slot) {
            case ShotSurfaceRebuild.SLOT_POLLEN:
                return ShotFixtures.hive(ShotParams.POLLEN);
            case ShotSurfaceRebuild.SLOT_NECTAR:
                return ShotFixtures.hive(ShotParams.NECTAR);
            default:
                return ShotFixtures.lob();
        }
    }

    public static ShotSurfaceFile.Contents readAsset(File f) throws IOException {
        try (InputStream in = new FileInputStream(f)) {
            return ShotSurfaceFile.read(in);
        }
    }

    @Test
    public void writeCommittedShotSurfaces() throws IOException {
        Assume.assumeTrue("set -Pqb.writeShotSurface=true (or run :TeamCode:buildShotSurface)", enabled());
        File dir = new File(ASSET_ROOT);
        assertTrue("cannot make " + dir, dir.isDirectory() || dir.mkdirs());
        for (int slot = 0; slot < ShotSurfaceRebuild.SLOTS; slot++) {
            long t0 = System.nanoTime();
            ShotSurface s = committedSurface(slot);
            double buildS = (System.nanoTime() - t0) / 1e9;
            assertArrayEquals("the built surface has the committed inputs", ShotSurface.sha256(committedBlock(slot)),
                    s.inputHashBytes());
            File out = assetFile(slot);
            File tmp = new File(dir, out.getName() + ".tmp");
            try (OutputStream os = new BufferedOutputStream(new FileOutputStream(tmp))) {
                ShotSurfaceFile.write(s, os);
            }
            ShotSurfaceFile.Contents back = readAsset(tmp);
            assertEquals(s.contentCrc(), back.contentCrc);
            assertArrayEquals(s.inputHashBytes(), back.inputHash);
            assertEquals(ShotSurfaceFile.sizeBytes(s), tmp.length());
            assertTrue(out.getName() + " is " + tmp.length() + " bytes, over the 5 MB guard",
                    tmp.length() < MAX_ASSET_BYTES);
            if (out.exists() && !out.delete()) {
                throw new IOException("cannot replace " + out);
            }
            if (!tmp.renameTo(out)) {
                throw new IOException("cannot move " + tmp + " to " + out);
            }
            System.out.println(String.format(Locale.ROOT,
                    "buildShotSurface: %s %d bytes, %d of %d cells feasible, inputHash %016x, contentCrc %08x, %.1f s",
                    out.getName(), out.length(), s.feasibleCells(), s.grid().cells(), s.inputHash(), s.contentCrc(),
                    buildS));
        }
    }
}
