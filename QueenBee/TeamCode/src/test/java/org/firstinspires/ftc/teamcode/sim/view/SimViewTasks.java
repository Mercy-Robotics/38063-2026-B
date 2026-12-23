package org.firstinspires.ftc.teamcode.sim.view;

import org.junit.Assume;
import org.junit.Test;

import java.io.File;
import java.nio.file.Files;

/**
 * Gradle entry points: {@code :TeamCode:simMatch [-Pqb.seed] [-Pqb.scenario] [-Pqb.playS]} and {@code
 * :TeamCode:ascopeConvert -Pqb.log=<in> [-Pqb.out=<out>]}. Not run by unit tests.
 */
public class SimViewTasks {
    @Test
    public void simMatch() throws Exception {
        Assume.assumeTrue("runs from gradlew :TeamCode:simMatch", Boolean.getBoolean("qb.simMatch"));
        long seed = Long.parseLong(System.getProperty("qb.seed", "7").trim());
        String scenario = System.getProperty("qb.scenario", "").trim();
        if (scenario.isEmpty()) {
            scenario = SimViewRuns.SCENARIOS[0];
        }
        String play = System.getProperty("qb.playS", "").trim();
        SimViewRuns.Result r = SimViewRuns.recordTeleop(scenario, seed, play.isEmpty() ? -1.0 : Double.parseDouble(play),
                SimViewRuns.runsDir());
        System.out.println("simMatch: wrote " + r.log.getAbsolutePath() + " (" + r.recorder.frames + " frames, "
                + r.recorder.size() + " bytes)");
        System.out.println("simMatch: summary " + r.summary.getAbsolutePath());
    }

    @Test
    public void ascopeConvert() throws Exception {
        String in = System.getProperty("qb.log", "").trim();
        Assume.assumeTrue("runs from gradlew :TeamCode:ascopeConvert -Pqb.log=<file>", !in.isEmpty());
        File src = new File(in);
        String outName = System.getProperty("qb.out", "").trim();
        File out = outName.isEmpty() ? new File(src.getParentFile(), src.getName().replaceAll("\\.wpilog$", "")
                + "-ascope.wpilog") : new File(outName);
        AScopeLogConvert.Result r = AScopeLogConvert.run(Files.readAllBytes(src.toPath()),
                AScopeLogConvert.frameFromSystem());
        Files.write(out.toPath(), r.bytes);
        System.out.println("ascopeConvert: wrote " + out.getAbsolutePath());
        if (r.badRecords > 0) {
            System.out.println("ascopeConvert: WARNING " + r.badRecords + " input records could not be read and were"
                    + " left out (a payload that does not fit its type, or a record for an entry that is not open)");
        }
        if (r.truncated) {
            System.out.println("ascopeConvert: WARNING the input ends inside a record; the cut-off tail was left out");
        }
    }
}
