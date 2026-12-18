package org.firstinspires.ftc.teamcode.sim;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.RobotHooks;
import org.firstinspires.ftc.teamcode.config.Topics;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.core.KineticPort;
import org.firstinspires.ftc.teamcode.core.NanoSource;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.shot.ShotSurfaceSource;

/**
 * One sim run (TEST-PLAN.md 6.2): a {@link SimWorld}, a {@link SimTiming} plan, {@link SimParts}, and the real
 * {@link Robot}. Each {@link #loop}:
 * <ol>
 * <li>the timing plan starts the loop at the robot clock's reading; the physics advances to it;</li>
 * <li>{@code Field/Truth} (the true pose, frame {@code pedro}, no role) goes to the Kinetic port and to the optional
 * truth sink (LOG phase B writes it into the WPILOG); robot code never reads it;</li>
 * <li>{@code Robot.update()}: the sim IOs charge each transaction in program order, the physics advances to each
 * read's time, and each write lands at its own time;</li>
 * <li>the next loop starts at {@code max(start + T, end + spike)} (CHARGED) or 20 ms later (IDEAL).</li>
 * </ol>
 * No wall clock anywhere: a seed and a timing mode repeat bit for bit. The cost table is
 * {@link SimWorld.Options#costTable} ({@link IoCostTable#load()} by default); when FieldLab measured the EH timeout
 * (FL-01), the {@link HubLinkPlant} uses it (M2-PLAN.md G23). The {@code LoopTimer} reads the transaction cursor
 * unless the options name another source ({@code BudgetHarness}: the real clock, diagnostics only).
 */
public final class MatchRunner {
    /** The truth topic (ARCHITECTURE.md 19). */
    public static final String TRUTH_TOPIC = Topics.FIELD_TRUTH;
    /** Pedro's frame name in Kinetic. */
    public static final String TRUTH_FRAME = Topics.FRAME_PEDRO;

    /** Receives the true pose every loop (for the log; never for robot code). */
    public interface TruthSink {
        void truth(long nowNs, double xM, double yM, double headingRad, double vxMps, double vyMps, double omega);
    }

    public final SimWorld world;
    public final SimTiming timing;
    public final SimParts parts;
    public final Robot robot;
    private final KineticPort kinetic;
    private TruthSink truthSink;
    private long loopStartNs;
    private long loops;

    public MatchRunner(SimWorld.Options options, SimTiming.Mode mode, KineticPort kinetic, RobotHooks hooks) {
        world = new SimWorld(options);
        IoCostTable costs = options.costTable != null ? options.costTable : IoCostTable.load();
        timing = new SimTiming(mode, costs, options.seed);
        if (costs.ehTimeoutMeasured()) {
            world.hubLink.ehTimeoutMs = costs.ehTimeoutMs();
        }
        parts = new SimParts(world, timing);
        this.kinetic = kinetic != null ? kinetic : KineticPort.NONE;
        NanoSource loopTimerNanos = options.loopTimerNanos != null ? options.loopTimerNanos : timing::cursorNs;
        // a run that names no mode gets the shipping default, never the mode an earlier run in this JVM left behind
        applyEstMode(options.estMode >= 0 ? options.estMode : EST_DEFAULT);
        RobotHooks h = hooks != null ? hooks : new RobotHooks();
        if (h.shotSurfaces == ShotSurfaceSource.NONE) {
            h = h.withShotSurfaces(SimShotSurfaces.COMMITTED); // the sim flies the committed surfaces (M4)
        }
        if (h.worker == null) {
            h = h.withInlineRebuild(true); // the sim runs practice rebuilds inline, one row per INIT loop
        }
        robot = new Robot(parts, () -> loopStartNs, loopTimerNanos, this.kinetic, h);
        robot.seedPose(options.startXM, options.startYM, options.startHeadingRad);
        loopStartNs = world.nowNs();
    }

    /** An optional truth sink (null for none). */
    public void truthSink(TruthSink sink) {
        truthSink = sink;
    }

    /** The match phase the next loops read. */
    public void phase(MatchInputs.Phase phase) {
        parts.match.phase = phase;
    }

    /** The OpMode kind (AUTO, TELEOP, PIT, TUNING). */
    public void kind(MatchInputs.Kind kind) {
        parts.match.kind = kind;
    }

    /** The OpMode kind the loops read. */
    public MatchInputs.Kind kind() {
        return parts.match.kind;
    }

    /** One robot loop. */
    public void loop() {
        applyEstMode(world.options.estMode);
        timing.beginLoop(loopStartNs);
        world.advanceToNs(loopStartNs);
        SimChassis c = world.chassis;
        kinetic.pose(TRUTH_TOPIC, c.xM, c.yM, c.headingRad, TRUTH_FRAME);
        if (truthSink != null) {
            truthSink.truth(world.nowNs(), c.xM, c.yM, c.headingRad, c.vxMps, c.vyMps, c.omegaRadPerS);
        }
        robot.update();
        loopStartNs = timing.nextLoopStartNs();
        loops++;
    }

    /** {@code n} loops. */
    public void loops(int n) {
        for (int i = 0; i < n; i++) {
            loop();
        }
    }

    /** Loops run. */
    public long loopCount() {
        return loops;
    }

    /** The start time of the next loop (ns of sim time). */
    public long nextLoopStartNs() {
        return loopStartNs;
    }

    /** The run summary line (TEST-PLAN.md 6.2): code version, config hash, seed, timing mode and cost source. */
    public String summary(String follower) {
        return "SIM code=" + codeVersion() + " config=" + QbConfig.Meta.CONFIG_HASH + " seed=" + world.options.seed
                + " timing=" + timing.mode + " costs=" + timing.costWords() + " drive=" + world.options.drive
                + " follower=" + follower + (world.options.estMode >= 0 ? " est=" + world.options.estMode : "")
                + " loops=" + loops + " spikes=" + timing.spikes()
                + " simS=" + Math.round(world.nowS() * 1000.0) / 1000.0;
    }

    // ---- M3 options (M3-PLAN.md 6, G17, G19)

    /** {@code QbTuning.Loc.EST_MODE} codes (KineticPoseEstimator SHADOW and APPLY). */
    public static final int EST_SHADOW = 0;
    public static final int EST_APPLY = 1;
    /** The shipping default ({@code MatchDefaultsTest}): what a run that names no mode gets at construction. */
    public static final int EST_DEFAULT = EST_SHADOW;
    /** True when this tree has {@code QbTuning.Loc.EST_MODE} (always, since M3). */
    public static boolean hasEstMode() {
        return true;
    }

    /** Sets {@code QbTuning.Loc.EST_MODE} (a mode under 0 leaves it). */
    static void applyEstMode(int mode) {
        if (mode >= 0) {
            org.firstinspires.ftc.teamcode.config.QbTuning.Loc.EST_MODE = mode;
        }
    }

    /** {@code QbTuning.Loc.EST_MODE} now. */
    public static int estMode() {
        return org.firstinspires.ftc.teamcode.config.QbTuning.Loc.EST_MODE;
    }

    /** The seed set ({@code -Pqb.simSet=nightly} or the PR set, G17): "nightly" or "pr". */
    public static String simSet() {
        return LocTruth.nightly() ? "nightly" : "pr";
    }

    /** {@code pr} seeds in the PR set, {@code nightly} in the nightly set. */
    public static int seeds(int pr, int nightly) {
        return LocTruth.nightly() ? nightly : pr;
    }

    private static String codeVersion() {
        String v = System.getProperty("queenbee.codeVersion");
        return v == null || v.isEmpty() ? "dev" : v;
    }
}
