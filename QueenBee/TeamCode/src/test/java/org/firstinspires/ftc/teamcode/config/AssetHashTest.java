package org.firstinspires.ftc.teamcode.config;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import java.io.File;
import java.io.IOException;

import org.firstinspires.ftc.teamcode.shot.ShotSurface;
import org.firstinspires.ftc.teamcode.shot.ShotSurfaceFile;
import org.firstinspires.ftc.teamcode.shot.ShotSurfaceRebuild;
import org.firstinspires.ftc.teamcode.shot.ShotSurfaceWriter;
import org.junit.Test;

/**
 * CONFIG-GEN.md C14 (M4 plan 1.1, {@code AssetHashTest}): each committed {@code assets/queenbee/shot-*.bin} was built from
 * the current inputs (the committed {@code QbTuning.Shot} values, the event air, the robot's spin ratio from
 * {@code QbConfig}, the desktop step, and the grid). The header hash must equal the hash of the current input block,
 * and the data must be what the current builder makes from it (the CRC of a fresh build), else the test fails with
 * "shot-pollen.bin is stale: run ./gradlew buildShotSurface". Each file stays under the 5 MB guard.
 */
public class AssetHashTest {
    private static String stale(int slot) {
        return ShotSurfaceFile.assetName(slot) + " is stale: run ./gradlew buildShotSurface";
    }

    @Test
    public void everyCommittedSurfaceWasBuiltFromTheCurrentInputs() throws IOException {
        for (int slot = 0; slot < ShotSurfaceRebuild.SLOTS; slot++) {
            File f = ShotSurfaceWriter.assetFile(slot);
            assertTrue(stale(slot) + " (missing: " + f.getPath() + ")", f.isFile());
            assertTrue(f.getName() + " is over the 5 MB guard", f.length() < ShotSurfaceWriter.MAX_ASSET_BYTES);
            ShotSurfaceFile.Contents c;
            try {
                c = ShotSurfaceWriter.readAsset(f);
            } catch (ShotSurfaceFile.FormatException e) {
                throw new AssertionError(stale(slot) + " (" + e.getMessage() + ")", e);
            }
            double[] current = ShotSurfaceWriter.committedBlock(slot);
            assertArrayEquals(stale(slot) + " (the inputs changed)", ShotSurface.sha256(current), c.inputHash);
            assertEquals(stale(slot) + " (the builder changed: same inputs, different data)",
                    ShotSurfaceWriter.committedSurface(slot).contentCrc(), c.contentCrc);
        }
    }

    @Test
    public void theStaleMessageNamesTheAssetAndTheTask() {
        assertEquals("shot-pollen.bin is stale: run ./gradlew buildShotSurface", stale(ShotSurfaceRebuild.SLOT_POLLEN));
        assertEquals("shot-nectar.bin is stale: run ./gradlew buildShotSurface", stale(ShotSurfaceRebuild.SLOT_NECTAR));
        assertEquals("shot-lob.bin is stale: run ./gradlew buildShotSurface", stale(ShotSurfaceRebuild.SLOT_LOB));
    }
}
