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
 * The {@code buildShotSurface} entry (SHOT-PHYSICS.md 8.2 and 8.3, M4 plan G12): rebuilds the three committed surfaces
 * from the committed inputs and writes {@code assets/queenbee/shot-pollen.bin}, {@code shot-nectar.bin}, and
 * {@code shot-lob.bin}. Skipped unless {@code qb.writeShotSurface=true}:
 *
 * <pre>
 * .\gradlew.bat --offline :TeamCode:buildShotSurface
 * .\gradlew.bat --offline :TeamCode:testDebugUnitTest --tests "*ShotSurfaceWriter" -Pqb.writeShotSurface=true
 * </pre>
 *
 * The committed inputs ({@link #committedBlock}) are the one definition {@code AssetHashTest} also checks (CONFIG-GEN.md
 * C14): the committed {@code QbTuning.Shot} values ({@code ShotParams.defaults()}), the event air, the robot's spin ratio
 * Sspin0 (QbConfig geometry), the desktop step, and the slot's grid. A file is written to a temporary name, read back
 * and checked, and only then moved over the asset; each must stay under the 5 MB guard.
 */
public class ShotSurfaceWriter {
    /** The asset folder, relative to the TeamCode module (the unit tests' working directory). */
    public static final String ASSET_ROOT = "src/main/assets/" + ShotSurfaceFile.ASSET_DIR;
    /** The repository guard's per-file limit (tools/guards/check_public.py). */
    public static final long MAX_ASSET_BYTES = 5L * 1024 * 1024;

    /** True when {@code qb.writeShotSurface=true}. */
    public static boolean enabled() {
        return "true".equalsIgnoreCase(System.getProperty("qb.writeShotSurface", "false"));
    }

    /** The asset file of a slot. */
    public static File assetFile(int slot) {
        return new File(ASSET_ROOT, ShotSurfaceFile.assetName(slot));
    }

    /** The input block of a slot's committed surface (cheap: no build). */
    public static double[] committedBlock(int slot) {
        int piece = ShotSurfaceRebuild.slotPiece(slot);
        return ShotSurface.inputBlock(piece, ShotFixtures.ball(piece), ShotFixtures.air(), ShotFixtures.spinRatio(piece),
                ShotFixtures.BUILD_STEP_S, ShotSurfaceRebuild.slotGrid(slot));
    }

    /** A slot's committed surface, built from the committed inputs (once per test JVM, through ShotFixtures). */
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

    /** Reads an asset file's header and data (checked). */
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
