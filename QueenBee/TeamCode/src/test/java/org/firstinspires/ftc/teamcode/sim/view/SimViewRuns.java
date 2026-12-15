package org.firstinspires.ftc.teamcode.sim.view;

import org.firstinspires.ftc.teamcode.core.KineticPort;
import org.firstinspires.ftc.teamcode.sim.Scenarios;
import org.firstinspires.ftc.teamcode.sim.SimFiles;
import org.firstinspires.ftc.teamcode.sim.teleop.SimCalibration;
import org.firstinspires.ftc.teamcode.sim.teleop.TeleOpRun;

import java.io.File;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.Locale;

/**
 * Recorded sim matches (SIM-3D-DESIGN 7, {@code simMatch}): a TeleOp match from {@link Scenarios} with a
 * {@link SimRecorder} on every loop, written as {@code <yyyymmdd-hhmmss>-<scenario>-s<seed>.wpilog} plus a
 * {@code .summary.txt} (the run summary line and the referee report) under {@link #runsDir}.
 */
public final class SimViewRuns {
    private SimViewRuns() {
    }

    /** Scenario names {@link #teleop} knows. */
    public static final String[] SCENARIOS = {Scenarios.TELEOP_AUTOSCORE_SOLO, Scenarios.TELEOP_MANUAL};

    /** {@code -Dqb.simOut=<folder>}, else {@code QueenBee/build/sim-runs} (git-ignored). */
    public static File runsDir() {
        String out = System.getProperty("qb.simOut", "").trim();
        return out.isEmpty() ? new File(SimFiles.projectRoot(), "build/sim-runs") : new File(out);
    }

    /** A TeleOp scenario run in INIT with its field laid out, by name. */
    public static TeleOpRun teleop(String scenario, long seed) {
        if (Scenarios.TELEOP_AUTOSCORE_SOLO.equals(scenario)) {
            return Scenarios.teleopAutoScoreSolo(seed, KineticPort.NONE);
        }
        if (Scenarios.TELEOP_MANUAL.equals(scenario)) {
            return Scenarios.teleopManual(seed, KineticPort.NONE);
        }
        throw new IllegalArgumentException("unknown scenario " + scenario + "; known: "
                + String.join(", ", SCENARIOS));
    }

    /** The log and its summary from one recorded match. */
    public static final class Result {
        public final File log;
        public final File summary;
        public final SimRecorder recorder;
        public final TeleOpRun run;

        Result(File log, File summary, SimRecorder recorder, TeleOpRun run) {
            this.log = log;
            this.summary = summary;
            this.recorder = recorder;
            this.run = run;
        }
    }

    /**
     * Plays a whole TeleOp match of {@code scenario} at {@code seed} with the recorder on (INIT, START, to 0:00 and the
     * referee's assessment) and writes its files into {@code dir}. {@code playS} below 0 plays to the end; otherwise
     * only that many seconds of TELEOP.
     */
    public static Result recordTeleop(String scenario, long seed, double playS, File dir) throws IOException {
        SimCalibration.apply(); // the bench calibration a robot has before its first match (as TeleOpMatchSimTest)
        try {
            TeleOpRun run = teleop(scenario, seed);
            SimRecorder rec = new SimRecorder(run.runner, scenario);
            run.perLoop(rec::tick);
            run.init(Scenarios.TELEOP_INIT_S);
            run.start();
            if (playS < 0.0) {
                run.playToEnd();
            } else {
                run.play(playS);
            }
            rec.frame(run.world.nowNs());
            String stem = new SimpleDateFormat("yyyyMMdd-HHmmss", Locale.ROOT).format(new Date()) + "-" + scenario
                    + "-s" + seed;
            File log = rec.write(new File(dir, stem + ".wpilog"));
            File summary = new File(dir, stem + ".summary.txt");
            String text = run.runner.summary("teleop") + "\n" + "frames=" + rec.frames + " bytes=" + rec.size() + "\n\n"
                    + run.balls.referee().report(run.name, run.balls);
            Files.write(summary.toPath(), text.getBytes(StandardCharsets.UTF_8));
            return new Result(log, summary, rec, run);
        } finally {
            SimCalibration.restore();
        }
    }
}
