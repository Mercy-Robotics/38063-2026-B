package org.firstinspires.ftc.teamcode.replay;

import java.io.File;
import java.lang.reflect.Array;
import java.lang.reflect.Field;
import java.lang.reflect.Modifier;
import java.nio.file.Files;
import java.security.MessageDigest;
import java.util.ArrayDeque;
import java.util.Arrays;
import java.util.Deque;
import java.util.function.Consumer;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.RobotHooks;
import org.firstinspires.ftc.teamcode.config.TuningSnapshot;
import org.firstinspires.ftc.teamcode.core.KineticPort;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.io.Outputs;
import org.firstinspires.ftc.teamcode.io.replay.ReplayLog;
import org.firstinspires.ftc.teamcode.io.replay.ReplayParts;
import org.firstinspires.ftc.teamcode.logging.LogMetadata;
import org.firstinspires.ftc.teamcode.logging.LogRecord;
import org.firstinspires.ftc.teamcode.logging.LogSchema;
import org.firstinspires.ftc.teamcode.shot.ShotSurfaceSource;
import org.firstinspires.ftc.teamcode.sim.GoldenRuns;
import org.firstinspires.ftc.teamcode.sim.SimShotSurfaces;

/**
 * Replays a Queen Bee log through the real {@link Robot} on {@link ReplayParts} and compares every output bit for bit
 * (ARCHITECTURE.md 15, TEST-PLAN.md 5.2, M1-PLAN.md 6.2). Each loop: the logged inputs (and the logged timing, tuning,
 * and worker inputs, applied by {@code Robot} through {@code Parts.readExtras}) go in, one {@code Robot.update()} runs, and
 * the robot's {@link Outputs} and {@link LoopContext}, and the shot step's {@code /Shot/Solution} and {@code /Shot/Fire}
 * records, must equal the logged records byte for byte. On the first
 * difference it stops and reports the loop, the output field, both values, and the last 5 input groups that changed.
 * <p>
 * The code the log does not hold (the robot hooks) is passed in; for the golden {@code g00} that is
 * {@link GoldenRuns#hooks}. The start-pose seed and the alliance are logged inputs ({@code MatchInputs}), so no setup
 * hook is needed (a {@code Robot.seedPose} call during a replay is ignored). A CLI entry ({@link #main}) replays a file
 * the same way.
 * <p>
 * M4: the robot flies the committed shot surfaces ({@link SimShotSurfaces}); a logged surface swap is rebuilt from the
 * logged tuning by the shot step's replay path, and a swap it cannot match bit for bit is reported as
 * "surface not bit-identical" (SHOT-PHYSICS.md 13).
 */
public final class ReplayHarness {
    private ReplayHarness() {
    }

    /** Called between replayed loops (a test-only wall-clock sleep: replay speed must change nothing). */
    public interface Pacer {
        void between(int loop);
    }

    /** The shot step's records compared after the outputs (not in {@link Result#outputHash}). */
    static final String[] SHOT_NAMES = {LogSchema.SHOT_SOLUTION, LogSchema.SHOT_FIRE};

    /** No pacing. */
    public static final Pacer NONE = loop -> {
    };

    /** A replay's outcome. */
    public static final class Result {
        /** Loops replayed (up to and including a differing loop). */
        public int loops;
        /** Loops in the valid part of the log. */
        public int validLoops;
        /** Empty when every output matched, else the report of the first difference. */
        public String difference = "";
        /** SHA-256 (hex) over every replayed loop's output records: equal hashes mean equal decisions. */
        public String outputHash = "";
        /** {@code ReplayLog.validity()}. */
        public String validity = "";

        public boolean matched() {
            return difference.isEmpty();
        }
    }

    /** Replays {@code g00}-style SIM log bytes with the golden's hooks and no setup hook (the seed is in the log). */
    public static Result replayG00(byte[] wpilog, Pacer pacer) throws Exception {
        return replay(wpilog, LogMetadata.World.SIM, GoldenRuns.hooks(KineticPort.NONE, null), null, pacer);
    }

    /**
     * Replays {@code wpilog} (a log of {@code world}) with {@code hooks} (no recorder needed) after {@code setup} ran on
     * the new robot.
     */
    public static Result replay(byte[] wpilog, LogMetadata.World world, RobotHooks hooks, Consumer<Robot> setup,
                                Pacer pacer) throws Exception {
        TuningSnapshot tuning = TuningSnapshot.take();  // replay writes the logged tuning changes into QbTuning
        try {
            return replayInner(wpilog, world, hooks, setup, pacer);
        } finally {
            tuning.restore();
        }
    }

    private static Result replayInner(byte[] wpilog, LogMetadata.World world, RobotHooks hooks, Consumer<Robot> setup,
                                      Pacer pacer) throws Exception {
        LogSchema schema = LogSchema.standard(world);
        ReplayLog log = ReplayLog.parse(wpilog, schema);
        ReplayParts parts = new ReplayParts(log);
        RobotHooks h = hooks != null ? hooks : new RobotHooks();
        if (h.shotSurfaces == ShotSurfaceSource.NONE) {
            h = h.withShotSurfaces(SimShotSurfaces.COMMITTED); // the committed surfaces, as the live run had (M4)
        }
        Robot robot = new Robot(parts, parts.clock(), KineticPort.NONE, h);
        if (setup != null) {
            setup.accept(robot);
        }
        Result res = new Result();
        res.validLoops = log.validLoops();
        res.validity = log.validity();
        MessageDigest md = MessageDigest.getInstance("SHA-256");
        LogRecord rec = new LogRecord();
        Deque<String> changed = new ArrayDeque<>();
        byte[][] lastIn = new byte[schema.inputGroups()][];
        try {
            while (parts.advance()) {
                int i = parts.cursor();
                for (int g = 0; g < schema.inputGroups(); g++) {
                    byte[] b = log.input(i, g);
                    if (b != null && !Arrays.equals(b, lastIn[g])) {
                        if (lastIn[g] != null) {
                            changed.addLast("loop " + log.loopIndex(i) + " Inputs/" + schema.inputGroupName(g));
                            if (changed.size() > 5) {
                                changed.removeFirst();
                            }
                        }
                        lastIn[g] = b;
                    }
                }
                robot.update();
                res.loops++;
                rec.clear();
                robot.loopContext().write(rec);
                byte[] ctxBytes = Arrays.copyOf(rec.bytes(), rec.length());
                if (!Arrays.equals(ctxBytes, log.loopContext(i))) {
                    res.difference = "loop " + log.loopIndex(i) + ": the replayed LoopContext differs from the logged one"
                            + lastChanges(changed);
                    break;
                }
                for (int g = 0; g < schema.outputGroups(); g++) {
                    rec.clear();
                    schema.writeOutput(g, robot.outputs(), rec);
                    byte[] mine = Arrays.copyOf(rec.bytes(), rec.length());
                    byte[] logged = log.output(i, g);
                    md.update(mine);
                    if (!Arrays.equals(mine, logged)) {
                        res.difference = "loop " + log.loopIndex(i) + ": Outputs/" + schema.outputGroupName(g) + " "
                                + fieldDifference(schema, g, robot.outputs(), logged) + lastChanges(changed);
                        break;
                    }
                }
                if (!res.difference.isEmpty()) {
                    break;
                }
                for (int k = 0; k < SHOT_NAMES.length; k++) {
                    byte[] logged = log.shot(i, k);
                    if (logged == null) {
                        continue; // a log from before the shot step logged it
                    }
                    rec.clear();
                    if (k == 0) {
                        robot.state().shot.write(rec);
                    } else {
                        robot.state().fire.write(rec);
                    }
                    if (!Arrays.equals(Arrays.copyOf(rec.bytes(), rec.length()), logged)) {
                        res.difference = "loop " + log.loopIndex(i) + ": " + SHOT_NAMES[k]
                                + " differs from the logged record" + lastChanges(changed);
                        break;
                    }
                }
                if (!res.difference.isEmpty()) {
                    break;
                }
                pacer.between(i);
            }
        } finally {
            robot.stop();
        }
        long misses = robot.shotStep().rebuild().swapMisses();
        if (res.difference.isEmpty() && misses > 0) {
            // SHOT-PHYSICS.md 13: a logged surface swap that replay could not rebuild bit for bit
            res.difference = "surface not bit-identical: " + misses + " logged shot-surface swap(s) had no matching"
                    + " rebuilt surface";
        }
        res.outputHash = hex(md.digest());
        return res;
    }

    private static String lastChanges(Deque<String> changed) {
        return "; last input changes: " + (changed.isEmpty() ? "none" : String.join(", ", changed));
    }

    /** Names the first field of group {@code g} whose replayed value differs from the logged one, with both values. */
    static String fieldDifference(LogSchema schema, int g, Outputs replayed, byte[] logged) {
        if (logged == null) {
            return "was never logged";
        }
        Outputs fromLog = new Outputs();
        LogRecord r = new LogRecord();
        r.load(logged, 0, logged.length);
        schema.readOutput(g, fromLog, r);
        try {
            for (Field top : Outputs.class.getFields()) {
                Object a = top.get(replayed);
                Object b = top.get(fromLog);
                String d = firstFieldDiff(top.getName(), a, b);
                if (d != null) {
                    return d;
                }
            }
        } catch (IllegalAccessException e) {
            return "differs (fields not readable: " + e + ")";
        }
        return "differs in its bytes (no public field differs)";
    }

    private static String firstFieldDiff(String path, Object a, Object b) throws IllegalAccessException {
        if (a == null || b == null) {
            return a == b ? null : path + ": replayed " + a + ", logged " + b;
        }
        Class<?> c = a.getClass();
        if (c.isArray()) {
            int n = Array.getLength(a);
            for (int i = 0; i < n; i++) {
                String d = firstFieldDiff(path + "[" + i + "]", Array.get(a, i), Array.get(b, i));
                if (d != null) {
                    return d;
                }
            }
            return null;
        }
        if (c == Double.class) {
            long x = Double.doubleToRawLongBits((Double) a);
            long y = Double.doubleToRawLongBits((Double) b);
            return x == y ? null : path + ": replayed " + a + ", logged " + b;
        }
        if (c.isPrimitive() || c == Boolean.class || c == Integer.class || c == Long.class || c.isEnum()
                || c == String.class || Number.class.isAssignableFrom(c)) {
            return a.equals(b) ? null : path + ": replayed " + a + ", logged " + b;
        }
        for (Field f : c.getDeclaredFields()) {
            if (Modifier.isStatic(f.getModifiers()) || f.isSynthetic()) {
                continue;
            }
            f.setAccessible(true);
            String d = firstFieldDiff(path + "." + f.getName(), f.get(a), f.get(b));
            if (d != null) {
                return d;
            }
        }
        return null;
    }

    static String hex(byte[] b) {
        StringBuilder s = new StringBuilder();
        for (byte x : b) {
            s.append(String.format("%02x", x & 0xff));
        }
        return s.toString();
    }

    /**
     * CLI: {@code ReplayHarness <file.wpilog>} replays a {@code g00}-style SIM log with the golden's hooks and prints the
     * result (laptop only; exit code 1 on a difference).
     */
    public static void main(String[] args) throws Exception {
        if (args.length != 1) {
            System.err.println("usage: ReplayHarness <file.wpilog>");
            System.exit(2);
        }
        Result r = replayG00(Files.readAllBytes(new File(args[0]).toPath()), NONE);
        System.out.println("replayed " + r.loops + " of " + r.validLoops + " loops; outputs sha256 " + r.outputHash
                + (r.validity.isEmpty() ? "" : "; " + r.validity));
        if (!r.matched()) {
            System.out.println("FIRST DIFFERENCE: " + r.difference);
            System.exit(1);
        }
    }
}
