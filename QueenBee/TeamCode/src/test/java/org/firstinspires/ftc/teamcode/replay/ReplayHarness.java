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
 * Replays a log through the real {@link Robot} on {@link ReplayParts}: each loop's {@link LoopContext}, {@link Outputs},
 * and {@code /Shot} records must equal the logged ones byte for byte. It stops at the first difference and reports the
 * loop, the field, both values, and the last 5 input changes. The robot hooks are not in the log, so they are passed in;
 * the start-pose seed and the alliance are logged inputs.
 */
public final class ReplayHarness {
    private ReplayHarness() {
    }

    /** Called between replayed loops (a test-only wall-clock sleep: replay speed must change nothing). */
    public interface Pacer {
        void between(int loop);
    }

    private static final String[] SHOT_NAMES = {LogSchema.SHOT_SOLUTION, LogSchema.SHOT_FIRE};

    public static final Pacer NONE = loop -> { };

    public static final class Result {
        /** Loops replayed (up to and including a differing loop). */
        public int loops;
        public int validLoops;
        /** Empty when every output matched, else the report of the first difference. */
        public String difference = "";
        /** SHA-256 (hex) over every replayed loop's output records: equal hashes mean equal decisions. */
        public String outputHash = "";
        public String validity = "";

        public boolean matched() {
            return difference.isEmpty();
        }
    }

    /** Replays {@code g00}-style SIM log bytes with the golden's hooks and no setup hook (the seed is in the log). */
    public static Result replayG00(byte[] wpilog, Pacer pacer) throws Exception {
        return replay(wpilog, LogMetadata.World.SIM, GoldenRuns.hooks(KineticPort.NONE, null), null, pacer);
    }

    /** Replays {@code wpilog} after {@code setup} (may be null) ran on the new robot. */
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
        RobotHooks h = hooks.shotSurfaces == ShotSurfaceSource.NONE
                ? hooks.withShotSurfaces(SimShotSurfaces.COMMITTED) : hooks; // the committed surfaces, as the live run had
        Robot robot = new Robot(parts, parts.clock(), KineticPort.NONE, h);
        if (setup != null) {
            setup.accept(robot);
        }
        Result res = new Result();
        res.validLoops = log.validLoops();
        res.validity = log.validity();
        MessageDigest md = MessageDigest.getInstance("SHA-256");
        Deque<String> changed = new ArrayDeque<>();
        byte[][] lastIn = new byte[schema.inputGroups()][];
        try {
            while (res.matched() && parts.advance()) {
                int i = parts.cursor();
                noteInputChanges(log, i, lastIn, changed);
                robot.update();
                res.loops++;
                String difference = compareLoop(robot, log, i, md);
                if (!difference.isEmpty()) {
                    res.difference = "loop " + log.loopIndex(i) + ": " + difference + "; last input changes: "
                            + (changed.isEmpty() ? "none" : String.join(", ", changed));
                } else {
                    pacer.between(i);
                }
            }
        } finally {
            robot.stop();
        }
        long misses = robot.shotStep().rebuild().swapMisses();
        if (res.difference.isEmpty() && misses > 0) {
            // A logged surface swap that replay could not rebuild bit for bit
            res.difference = "surface not bit-identical: " + misses + " logged shot-surface swap(s) had no matching"
                    + " rebuilt surface";
        }
        res.outputHash = hex(md.digest());
        return res;
    }

    /** Keeps the last 5 input groups that changed. */
    private static void noteInputChanges(ReplayLog log, int i, byte[][] last, Deque<String> changed) {
        for (int g = 0; g < last.length; g++) {
            byte[] b = log.input(i, g);
            if (b == null || Arrays.equals(b, last[g])) {
                continue;
            }
            if (last[g] != null) {
                changed.addLast("loop " + log.loopIndex(i) + " Inputs/" + log.schema().inputGroupName(g));
                if (changed.size() > 5) {
                    changed.removeFirst();
                }
            }
            last[g] = b;
        }
    }

    /** The first difference of this loop, or empty. Every compared output also goes into {@code md}. */
    private static String compareLoop(Robot robot, ReplayLog log, int i, MessageDigest md) {
        LogRecord rec = new LogRecord();
        robot.loopContext().write(rec);
        if (!Arrays.equals(written(rec), log.loopContext(i))) {
            return "the replayed LoopContext differs from the logged one";
        }
        LogSchema schema = log.schema();
        for (int g = 0; g < schema.outputGroups(); g++) {
            rec.clear();
            robot.outputs().group(g).write(rec);
            byte[] mine = written(rec);
            md.update(mine);
            if (!Arrays.equals(mine, log.output(i, g))) {
                return "Outputs/" + schema.outputGroupName(g) + " " + fieldDifference(g, robot.outputs(), log.output(i, g));
            }
        }
        for (int k = 0; k < SHOT_NAMES.length; k++) {
            byte[] logged = log.shot(i, k);
            rec.clear();
            if (k == 0) {
                robot.state().shot.write(rec);
            } else {
                robot.state().fire.write(rec);
            }
            if (logged != null && !Arrays.equals(written(rec), logged)) {
                return SHOT_NAMES[k] + " differs from the logged record";
            }
        }
        return "";
    }

    private static byte[] written(LogRecord r) {
        return Arrays.copyOf(r.bytes(), r.length());
    }

    /** Names the first field of group {@code g} whose replayed value differs from the logged one, with both values. */
    private static String fieldDifference(int g, Outputs replayed, byte[] logged) {
        if (logged == null) {
            return "was never logged";
        }
        Outputs fromLog = new Outputs();
        LogRecord r = new LogRecord();
        r.load(logged, 0, logged.length);
        fromLog.group(g).read(r);
        try {
            String d = firstFieldDiff("group", replayed.group(g), fromLog.group(g));
            if (d != null) {
                return d;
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
