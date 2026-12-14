package org.firstinspires.ftc.teamcode.sim;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.RobotHooks;
import org.firstinspires.ftc.teamcode.config.Topics;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.core.KineticPort;
import org.firstinspires.ftc.teamcode.io.MatchInputs;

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
 * No wall clock anywhere: a seed and a timing mode repeat bit for bit.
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
        timing = new SimTiming(mode, IoCostTable.load(), options.seed);
        parts = new SimParts(world, timing);
        this.kinetic = kinetic != null ? kinetic : KineticPort.NONE;
        robot = new Robot(parts, () -> loopStartNs, timing::cursorNs, this.kinetic, hooks);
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

    /** One robot loop. */
    public void loop() {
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
                + " follower=" + follower + " loops=" + loops + " spikes=" + timing.spikes()
                + " simS=" + Math.round(world.nowS() * 1000.0) / 1000.0;
    }

    private static String codeVersion() {
        String v = System.getProperty("queenbee.codeVersion");
        return v == null || v.isEmpty() ? "dev" : v;
    }
}
