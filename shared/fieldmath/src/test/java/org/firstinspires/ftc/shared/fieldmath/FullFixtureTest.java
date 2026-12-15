package org.firstinspires.ftc.shared.fieldmath;

import static org.junit.Assert.assertEquals;

import java.io.File;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.OutputStream;

import org.junit.Test;

/**
 * Keeps {@code fieldlab/full-fixture.json} equal to {@link FullFixture}'s output, so the shared fixture never drifts from
 * its generator. {@code -PupdateGolden=full-fixture} rewrites the resource (then rerun the tests).
 */
public class FullFixtureTest {
    static final String GOLDEN_NAME = "full-fixture";

    @Test
    public void resourceMatchesTheGenerator() throws IOException {
        String want = FullFixture.text();
        if (GOLDEN_NAME.equals(System.getProperty("qb.updateGolden", ""))) {
            File f = FullFixture.sourceFile();
            f.getParentFile().mkdirs();
            OutputStream out = new FileOutputStream(f);
            try {
                out.write(want.getBytes("UTF-8"));
            } finally {
                out.close();
            }
            System.out.println("rewrote " + f);
            return;
        }
        assertEquals("full-fixture.json differs from FullFixture (regenerate with -PupdateGolden=full-fixture)", want,
                FullFixture.resource());
    }
}
