package org.firstinspires.ftc.teamcode.shotfit;

import java.io.File;
import java.io.IOException;

import org.junit.Assume;
import org.junit.Test;

/**
 * Runs {@link ShotFit} on a session folder (data/shotfit/README.md): <pre> gradlew :TeamCode:testDebugUnitTest --tests
 * "*ShotFitCli" -Pqb.shotFitDir=data/shotfit/2026-12-20-c1 </pre> Skipped when {@code qb.shotFitDir} is empty. Prints
 * the report and writes {@code fit-report.txt} into the folder. An unaccepted fit is a result, not a failure.
 */
public class ShotFitCli {
    @Test
    public void fitSessionFolder() throws IOException {
        String dir = System.getProperty("qb.shotFitDir", "");
        Assume.assumeTrue("set -Pqb.shotFitDir=<session folder> to run the fit", !dir.trim().isEmpty());
        run(resolve(dir.trim()));
    }

    /** Command-line entry: {@code ShotFitCli <session folder> [--spin-decay]}. */
    public static void main(String[] args) throws IOException {
        if (args.length < 1) {
            System.err.println("usage: ShotFitCli <session folder> [--spin-decay]");
            return;
        }
        ShotFit.Options o = new ShotFit.Options();
        o.fitSpinDecay = args.length > 1 && "--spin-decay".equals(args[1]);
        runWith(resolve(args[0]), o);
    }

    static ShotFit.Result run(File dir) throws IOException {
        return runWith(dir, new ShotFit.Options());
    }

    static ShotFit.Result runWith(File dir, ShotFit.Options o) throws IOException {
        if (!new File(dir, "shots.csv").isFile()) {
            throw new IOException("no shots.csv in " + dir);
        }
        ShotFit.Session s = ShotFitIo.read(dir);
        ShotFit.Result r = ShotFit.fit(s, o);
        File rep = ShotFitIo.writeReport(r, dir);
        System.out.println(r.report());
        System.out.println("Report written to " + rep.getName() + " in the session folder.");
        return r;
    }

    /** A relative folder is taken from the repository root (above the folder with settings.gradle). */
    static File resolve(String path) {
        File f = new File(path);
        if (f.isAbsolute()) {
            return f;
        }
        File d = new File(System.getProperty("user.dir")).getAbsoluteFile();
        while (d != null && !new File(d, "settings.gradle").isFile()) {
            d = d.getParentFile();
        }
        File repo = d == null ? null : d.getParentFile();
        if (repo != null && new File(repo, path).exists()) {
            return new File(repo, path);
        }
        return f.getAbsoluteFile();
    }
}
