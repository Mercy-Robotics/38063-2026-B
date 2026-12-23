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

/** Each committed {@code assets/queenbee/shot-*.bin} is what the current builder makes from the current inputs. */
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
}
