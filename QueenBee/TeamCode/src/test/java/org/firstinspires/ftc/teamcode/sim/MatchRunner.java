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
 * One sim run: {@link SimWorld}, {@link SimTiming}, {@link SimParts}, and the real {@link Robot}. No wall clock, so
 * a seed and timing mode repeat bit for bit.
 */
public final class MatchRunner {
    /** The truth topic. */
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
    private org.firstinspires.ftc.teamcode.superstructure.TurretZero.Carry carry = new org.firstinspires.ftc.teamcode.superstructure.TurretZero.Carry();
    private org.firstinspires.ftc.teamcode.world.FlowerBelief.Carry flowerCarry = new org.firstinspires.ftc.teamcode.world.FlowerBelief.Carry();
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
        RobotHooks h = hooks != null ? hooks : new RobotHooks();
        if (h.shotSurfaces == ShotSurfaceSource.NONE) {
            h = h.withShotSurfaces(SimShotSurfaces.COMMITTED); // the sim flies the committed surfaces
        }
        if (h.worker == null) {
            h = h.withInlineRebuild(true); // the sim runs practice rebuilds inline, one row per INIT loop
        }
        robot = new Robot(parts, () -> loopStartNs, loopTimerNanos, this.kinetic, h);
        robot.turretCarry(carry);
        robot.flowerCarry(flowerCarry);
        if (options.estMode >= 0) {
            robot.localization().localizer().setEstimatorMode(options.estMode);
        }
        robot.seedPose(options.startXM, options.startYM, options.startHeadingRad);
        loopStartNs = world.nowNs();
    }

    /** The next OpMode on the same robot, field, and clock (TELEOP after AUTO). */
    public MatchRunner(MatchRunner prior, RobotHooks h) {
        world = prior.world;
        timing = prior.timing;
        parts = prior.parts;
        kinetic = prior.kinetic;
        loopStartNs = prior.loopStartNs;
        h = h.withShotSurfaces(SimShotSurfaces.COMMITTED);
        robot = new Robot(parts, () -> loopStartNs, timing::cursorNs, kinetic, h);
        carry = prior.carry;
        flowerCarry = prior.flowerCarry;
        robot.turretCarry(carry);
        robot.flowerCarry(flowerCarry);
        org.firstinspires.ftc.teamcode.RobotState s = prior.robot.state();
        robot.seedPose(s.xM, s.yM, s.headingRad);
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

    /** The run summary line: code version, config hash, seed, timing mode and cost source. */
    public String summary(String follower) {
        return "SIM code=" + codeVersion() + " config=" + QbConfig.Meta.CONFIG_HASH + " seed=" + world.options.seed
                + " timing=" + timing.mode + " costs=" + timing.costWords() + " drive=" + world.options.drive
                + " follower=" + follower + (world.options.estMode >= 0 ? " est=" + world.options.estMode : "")
                + " loops=" + loops + " spikes=" + timing.spikes()
                + " simS=" + Math.round(world.nowS() * 1000.0) / 1000.0;
    }

    // ---- localization options

    /** {@code QbLocalizer.setEstimatorMode} codes (KineticPoseEstimator SHADOW and APPLY). */
    public static final int EST_SHADOW = 0;
    public static final int EST_APPLY = 1;
    /** "nightly" or "pr", from {@code -Pqb.simSet=nightly}. */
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
