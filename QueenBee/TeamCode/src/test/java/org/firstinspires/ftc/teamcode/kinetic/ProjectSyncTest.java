package org.firstinspires.ftc.teamcode.kinetic;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import com.kinetic.auto.KineticAuto;
import com.kinetic.auto.KineticProject;
import com.kinetic.core.AutoFiles;

import org.firstinspires.ftc.teamcode.game.FieldFrames;
import org.junit.After;
import org.junit.Test;

import java.io.File;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.ArrayList;
import java.util.List;

/**
 * KINETIC-PLAN.md 16.1 {@code ProjectSyncTest} (the field-size part; the robot block waits for M6): Queen Bee's
 * {@code kinetic.project.json} (written by {@code tools/qbdata/emit.py} from {@code field.size}, CONFIG-GEN.md 9.7) sets
 * {@code fieldSizeIn} to {@link FieldFrames#SIZE_IN}, so Kinetic's paths, keep-outs, collision checks, and alliance flips
 * use the same field size as {@code FieldFrames}, never the pinned library's default (kinetic-requests.md B8).
 */
public class ProjectSyncTest {
    private static final String ASSET_DIR = "src/main/assets/" + AutoFiles.ASSET_DIR;

    @After
    public void restore() {
        KineticAuto.setFiles(null);
    }

    /** The TeamCode module folder (the unit tests run in it or in the Android project above it). */
    private static File assetDir() {
        File d = new File(System.getProperty("user.dir")).getAbsoluteFile();
        File here = new File(d, ASSET_DIR);
        if (here.isDirectory()) {
            return here;
        }
        File below = new File(d, "TeamCode/" + ASSET_DIR);
        assertTrue("assets/kinetic not found from " + d, below.isDirectory());
        return below;
    }

    private static String projectText() throws IOException {
        return new String(Files.readAllBytes(new File(assetDir(), AutoFiles.PROJECT_FILE).toPath()),
                StandardCharsets.UTF_8);
    }

    @Test
    public void theProjectFileSetsTheFieldSize() throws IOException {
        List<String> warnings = new ArrayList<String>();
        KineticProject p = KineticProject.parse(projectText(), warnings);
        assertTrue(warnings.toString(), warnings.isEmpty());
        assertEquals(FieldFrames.SIZE_IN, p.fieldSizeIn, 1e-9);
        assertEquals("pedro", p.frame);
        assertEquals("rotate180", p.allianceFlip);
        assertEquals("red", p.defaultAlliance);
    }

    @Test
    public void kineticLoadsTheProjectWithQueenBeesFieldSize() {
        KineticAuto.setFiles(new AutoFiles(assetDir(), null));
        assertEquals(FieldFrames.SIZE_IN, KineticAuto.project().fieldSizeIn, 1e-9);
    }
}
