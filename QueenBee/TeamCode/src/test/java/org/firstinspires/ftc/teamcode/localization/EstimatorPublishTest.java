package org.firstinspires.ftc.teamcode.localization;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

import java.io.File;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;

import org.firstinspires.ftc.teamcode.core.CountingKineticPort;
import org.junit.Test;

/**
 * LOCALIZATION.md 12.4 (ARCHITECTURE.md 21): the estimator is published only by step 15 through
 * {@code KineticPort.estimator}; no FUSION class calls the pinned estimator's {@code send()} or holds a port. The
 * localizer builds exactly one estimator and keeps it for the OpMode (a re-seed resets it in place).
 */
public class EstimatorPublishTest {
    private static final String[] FUSION_FILES = {"QbLocalizer", "TagUpdate", "RangeLayer", "PoseViews", "DriftMeter",
        "WallUpdate", "ContactAnchors", "TagSolver", "CameraChain"};

    private static File projectRoot() {
        File d = new File(System.getProperty("user.dir")).getAbsoluteFile();
        while (d != null && !new File(d, "settings.gradle").isFile()) {
            d = d.getParentFile();
        }
        assertNotNull(d);
        return d;
    }

    private static String code(String pkgDir, String name) throws IOException {
        File f = new File(projectRoot(), "TeamCode/src/main/java/org/firstinspires/ftc/teamcode/" + pkgDir + "/" + name
                + ".java");
        String s = new String(Files.readAllBytes(f.toPath()), StandardCharsets.UTF_8);
        return s.replaceAll("(?s)/\\*.*?\\*/", "").replaceAll("//[^\\n]*", "").replaceAll("\"(?:\\\\.|[^\"\\\\])*\"",
                "\"\"");
    }

    @Test
    public void noFusionClassSendsOrHoldsAPort() throws IOException {
        for (String n : FUSION_FILES) {
            String c = code("localization", n);
            assertFalse(n + " calls send()", c.matches("(?s).*\\.send\\s*\\(.*"));
            assertFalse(n + " holds a KineticPort", c.contains("KineticPort"));
        }
        String v = code("subsystems", "Vision");
        assertFalse("Vision calls send()", v.matches("(?s).*\\.send\\s*\\(.*"));
    }

    @Test
    public void stepFifteenPublishesTheOneEstimator() {
        LocFixtures.Rig rig = new LocFixtures.Rig();
        CountingKineticPort port = new CountingKineticPort();
        rig.at(LocFixtures.VIEW[0], LocFixtures.VIEW[1], LocFixtures.VIEW[2]).seedAtTruth().hivesConfirmed();
        com.kinetic.KineticPoseEstimator est = rig.loc.estimator();
        for (int i = 0; i < 20; i++) {
            rig.frame();
            rig.step(0.02);
            port.estimator(rig.loc.estimator()); // what Robot step 15 does (CORE phase B)
        }
        rig.seed.set(PoseSeed.Kind.START, rig.x, rig.y, rig.h, 0.003, 0.025, 0.02, 0.0, rig.ctx.nowNs);
        rig.loc.seed(rig.seed);
        rig.step(0.02);
        port.estimator(rig.loc.estimator());
        assertEquals(21, port.estimators);
        assertSame(est, port.lastEstimator);
        assertTrue(port.calls.contains("estimator"));
        assertTrue("the estimator saw the frames", est.count(com.kinetic.KineticPoseEstimator.ACCEPTED) > 0);
    }
}
