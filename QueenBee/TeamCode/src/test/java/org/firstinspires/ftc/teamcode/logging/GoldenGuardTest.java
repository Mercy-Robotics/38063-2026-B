package org.firstinspires.ftc.teamcode.logging;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import org.junit.Assume;
import org.junit.Test;

/** {@code -PupdateGolden=<name>} is refused while any local field or model override is set, so committed logs stay manual. */
public class GoldenGuardTest {
    private static final String NAME = "guard-test";

    @Test
    public void updateGoldenRefusesEveryLocalOverride() {
        Assume.assumeTrue("no override set by the build", LogTestFiles.localOverride() == null);
        String savedUpdate = System.getProperty("qb.updateGolden");
        try {
            System.setProperty("qb.updateGolden", NAME);
            assertTrue(LogTestFiles.updateGolden(NAME));
            assertFalse(LogTestFiles.updateGolden("replay"));
            for (String p : LogTestFiles.LOCAL_OVERRIDE_PROPERTIES) {
                System.setProperty(p, "1");
                try {
                    LogTestFiles.updateGolden(NAME);
                    fail(p + " must be refused");
                } catch (IllegalStateException expected) {
                    assertTrue(expected.getMessage(), expected.getMessage().contains("-D" + p));
                } finally {
                    System.clearProperty(p);
                }
                assertFalse("another golden is not asked for", LogTestFiles.updateGolden("replay"));
            }
        } finally {
            if (savedUpdate == null) {
                System.clearProperty("qb.updateGolden");
            } else {
                System.setProperty("qb.updateGolden", savedUpdate);
            }
        }
    }
}
