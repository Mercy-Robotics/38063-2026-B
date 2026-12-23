package org.firstinspires.ftc.teamcode.drive;

import com.pedropathing.algorithm.Algorithm;
import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.config.QbTuning;
import org.firstinspires.ftc.teamcode.core.KineticPort;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.io.DriveOutputs;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.io.OdometryInputs;
import org.firstinspires.ftc.teamcode.io.hardware.PedroDrivetrainShim;
import org.firstinspires.ftc.teamcode.io.hardware.PedroLocalizerShim;
import org.firstinspires.ftc.teamcode.math.Angles;

/**
 * The Pedro drive step (ARCHITECTURE.md 6.4, M1-PLAN.md 5.2): the single owner of Pedro's follower, and the only
 * {@code drive} class that imports Pedro.
 *
 * <ul>
 * <li>Each loop it copies {@code RobotState}'s pose view into {@link PedroLocalizerShim}, then calls
 * {@code follower.update(dt)} with the <b>logged</b> loop dt ({@code LoopContext.dtS}), never {@code update()}
 * (which reads the wall clock); {@link PedroDrivetrainShim} writes the four powers into {@link DriveOutputs}, whose
 * setter is the NaN guard. Source {@code PEDRO} while a path runs; zero power when idle. The zero-power behavior stays
 * BRAKE always: Pedro's FLOAT request on every {@code drive()} is recorded by the shim but never copied, so no path start
 * or stop costs a mode write and every later zero brakes.</li>
 * <li><b>A held pose is never followed</b> (AUTO-SPIN 6.1, LOCALIZATION.md 6.6.3): while a path is active and
 * {@code RobotState.poseTrusted} is false (the odometry reading was refused this loop), the follower and the leg are not
 * updated and the output is zero power (source {@code POSE_HOLD}, logged); the path resumes on the next trusted loop.
 * After {@link #UNTRUSTED_STOP_LOOPS} untrusted loops in a row the path stops and the leg ends ABORTED.</li>
 * <li>A path is started only through {@link #follow}. The start waits (the request is kept, not dropped) on the loop
 * the start pose was seeded, while the Pinpoint status is not READY, while the pose is not seeded, and outside
 * RUNNING (the AUTO-SPIN start rule), and with {@link Refusal#HOLD} while the localizer holds the drive or the AUTO
 * START assert and heading gate have not passed ({@code RobotState.loc.driveHold}, {@code RobotState.pathStartAllowed},
 * M3 G11). See {@link Refusal}.</li>
 * <li><b>The drive hold</b> (LOCALIZATION.md 6.6.5, 6.6.6): while {@code loc.driveHold} or {@code loc.pathBlocked} is
 * set an active path is not updated and the output is exactly 0 on all four wheels (source {@code POSE_HOLD});
 * {@code Robot} also writes the zeros after this step in AUTO. A hold that lasts for the rest of AUTO
 * ({@code loc.holdLatched}) stops the follower and ends the leg {@code HELD}; a hold that clears (the path block: an
 * unreliable or lost Pinpoint, trust not back, an unconfirmed SUSPECT heading) only freezes the path, which resumes
 * when it clears. The follower is fed the Pedro view ({@code RobotState.pedro*}, slewed, LOCALIZATION.md 11.3).</li>
 * <li><b>For {@code SpinWatchdog}</b> (6.6.6): {@link #headingErrorRad()} is Foresight's own heading error (the
 * closest point's target heading minus the heading), and {@link #pathTurnRadPerS()} the turn the path asks for: the
 * rate of the closest point's target heading plus the heading error over {@link #PATH_TURN_TAU_S}, so a planned turn
 * in place (a large heading error being closed) is never read as an unasked turn.</li>
 * <li>Each leg ends on {@link LegEnd} (logged pose, velocity, loop clock), never on {@code isBusy()} or a Pedro
 * timeout ({@code docs/m1/PEDRO-SPIKE.md}).</li>
 * <li>A Pedro exception stops the follower for the rest of the OpMode and is rethrown once, so the caller's
 * {@code PhaseGuard} raises {@code PHASE_DRIVE} (logged) and switches the drive to sticks-only; a failure caught in
 * {@link #stop()} is rethrown by the next {@link #step}.</li>
 * <li>The Kinetic Pedro adapter ({@code KineticPort.pedroAdapter}) runs at 10 Hz on the loop clock and never in
 * competition mode.</li>
 * </ul>
 */
public final class PedroBridge implements DriveStep {
    /** Foresight brake feedforward. */
    private static final double BRAKE_KF = 0.014526527017641266;
    /** Foresight coast feedforward. */
    private static final double COAST_KF = 0.017090031785460313;
    /** Foresight forward brake coefficient, linear term. */
    private static final double FORWARD_BRAKE_LINEAR = 0.08545190171248285;
    /** Foresight forward brake coefficient, quadratic term. */
    private static final double FORWARD_BRAKE_QUADRATIC = 7.867748276082713E-4;
    /** Natural forward deceleration with zero power. */
    private static final double FORWARD_DECEL_IPS2 = 31.244187272286222;
    /** Foresight forward gain past the switch distance. */
    private static final double FORWARD_KP_FAR = 0.21947691209783385;
    /** Foresight heading brake coefficient, linear term. */
    private static final double HEADING_BRAKE_LINEAR = 0.04404318438977835;
    /** Foresight heading brake coefficient, quadratic term. */
    private static final double HEADING_BRAKE_QUADRATIC = 0.005062298345053596;
    /** Error where the far gains take over. */
    private static final double KP_SWITCH_IN = 2.5;
    /** Largest power Foresight uses to brake. */
    private static final double MAX_BRAKING_POWER = 0.5;
    /** Fastest forward speed Foresight plans for. */
    private static final double MAX_FORWARD_VELOCITY_IPS = 62.965180376536885;
    /** Fastest sideways speed Foresight plans for. */
    private static final double MAX_STRAFE_VELOCITY_IPS = 52.76981865144997;
    /** Constant power added on both translational axes. */
    private static final double STATIC_PUSH = 0.055;
    /** Foresight strafe brake coefficient, linear term. */
    private static final double STRAFE_BRAKE_LINEAR = 0.03776262216454572;
    /** Foresight strafe brake coefficient, quadratic term. */
    private static final double STRAFE_BRAKE_QUADRATIC = 0.0016683811214108432;
    /** Natural sideways deceleration with zero power. */
    private static final double STRAFE_DECEL_IPS2 = 61.53369793155477;
    /** Foresight strafe gain past the switch distance. */
    private static final double STRAFE_KP_FAR = 0.2625500610094982;

    /** Why a requested path has not started yet. */
    public enum Refusal { NONE, NOT_RUNNING, NOT_READY, POSE_NOT_SEEDED, SEED_LOOP, HOLD, UNTRUSTED, FAILED }

    /** The Kinetic Pedro adapter period on the loop clock, s (10 Hz). */
    public static final double ADAPTER_PERIOD_S = 0.1;

    /** Untrusted-pose loops in a row that stop an active path (LOCALIZATION.md 6.6.3: 5 refusals in a row) [TUNE]. */
    public static final int UNTRUSTED_STOP_LOOPS = 5;

    /**
     * The time over which the heading controller is taken to close its error (s) [est]: the path asks for at least
     * {@code |heading error| / PATH_TURN_TAU_S} of turn. 15 deg of error is 60 deg/s, well over SpinWatchdog's
     * {@code SPIN_PATH_TURN_DPS} (15); 3 deg is 12 deg/s, under it.
     */
    public static final double PATH_TURN_TAU_S = 0.25;

    private final PedroLocalizerShim localizer = new PedroLocalizerShim();
    private final PedroDrivetrainShim drivetrain = new PedroDrivetrainShim();
    private final Follower follower;
    private final Algorithm algorithm;
    private final KineticPort kinetic;
    private final SticksDrive sticks = new SticksDrive();
    private final LegEnd leg = new LegEnd();

    private Path pendingPath;
    private double pendingXM;
    private double pendingYM;
    private double pendingHeadingRad;
    private double pendingBudgetS;
    private boolean active;
    private boolean failed;
    private boolean failureReported;
    private String failure = "";
    private int untrustedLoops;
    private long poseHoldLoops;
    private long poseStops;
    private Refusal refusal = Refusal.NONE;
    private double lastAdapterS = Double.NEGATIVE_INFINITY;
    private long pathsStarted;
    private long adapterCalls;
    private double headingErrorRad;
    private double pathTurnRadPerS;
    private boolean targetValid;
    private double lastTargetHeadingRad;
    private long holdLoops;
    private long heldStops;

    /** A bridge with Queen Bee's Foresight settings ({@link #foresightConfig()}). */
    public PedroBridge(KineticPort kinetic) {
        this(kinetic, foresightConfig());
    }

    public PedroBridge(KineticPort kinetic, ForesightConfig config) {
        this.kinetic = kinetic != null ? kinetic : KineticPort.NONE;
        this.follower = newFollower(localizer, drivetrain, config);
        this.algorithm = follower.algorithm();
    }

    /**
     * Builds a follower on the two shims (no hardware map; Pedro's {@code PinpointLocalizer} and {@code Mecanum} are
     * never built). In team main code only this class calls it; the sim's Pedro spike rig calls it too.
     */
    public static Follower newFollower(PedroLocalizerShim localizer, PedroDrivetrainShim drivetrain,
                                       ForesightConfig config) {
        return new Follower(localizer, drivetrain, new Foresight(config));
    }

    /** Queen Bee's Foresight settings (Pedro units: inches, inches per second, radians). */
    public static ForesightConfig foresightConfig() {
        return new ForesightConfig(PedroBridge::applyTuning);
    }

    /**
     * Fills a Foresight configuration from {@code QbTuning.DrivePath} (read once, when the follower is built). Placeholders
     * [TUNE on Queen Bee with Pedro's tuners, M9]: the StarterBot's Foresight Tuner result (2026-11-30) as the start, plus
     * a static push of 0.055 power on both translational axes (just under the 0.06 dead zone, so a hold can close the last
     * centimeters) and a braking power cap of 0.5 for the heavier robot; both checked against the sim's drive plants by
     * {@code SimSquareTest}. Proportional, static, and feedforward controllers only: a {@code Controller.pid},
     * {@code integral}, or {@code derivative} here would read the wall clock (verdict V1 rests on it;
     * {@code PedroTimeSourcesTest}).
     */
    public static void applyTuning(ForesightConfig c) {
        Controller forwardPrimary = Controller.proportional(FORWARD_KP_FAR);
        Controller forwardSecondary = Controller.proportional(QbTuning.DrivePath.FORWARD_KP_NEAR);
        Controller strafePrimary = Controller.proportional(STRAFE_KP_FAR);
        Controller strafeSecondary = Controller.proportional(QbTuning.DrivePath.STRAFE_KP_NEAR);
        Controller staticPush = Controller.staticFeedforward(STATIC_PUSH);
        c.forwardTranslational.set(Controller.sum(
                Controller.piecewise(forwardSecondary).put(KP_SWITCH_IN, forwardPrimary), staticPush));
        c.strafeTranslational.set(Controller.sum(
                Controller.piecewise(strafeSecondary).put(KP_SWITCH_IN, strafePrimary), staticPush));
        c.coast.set(Controller.proportionalFeedforward(COAST_KF));
        c.brake.set(Controller.proportionalFeedforward(BRAKE_KF));
        c.headingFeedback.set(Controller.proportional(QbTuning.DrivePath.HEADING_KP));
        c.headingBrakeCoefficients.set(Vector2D.cartesian(HEADING_BRAKE_LINEAR,
                HEADING_BRAKE_QUADRATIC));
        c.linearBrakeCoefficients.set(Matrix.diag(FORWARD_BRAKE_LINEAR,
                STRAFE_BRAKE_LINEAR));
        c.quadraticBrakeCoefficients.set(Matrix.diag(FORWARD_BRAKE_QUADRATIC,
                STRAFE_BRAKE_QUADRATIC));
        c.maxAchievableForwardVelocity.set(MAX_FORWARD_VELOCITY_IPS);
        c.maxAchievableStrafeVelocity.set(MAX_STRAFE_VELOCITY_IPS);
        c.naturalForwardDeceleration.set(FORWARD_DECEL_IPS2);
        c.naturalStrafeDeceleration.set(STRAFE_DECEL_IPS2);
        c.maxBrakingPower.set(MAX_BRAKING_POWER);
    }

    /**
     * Requests a path that ends at (x, y, heading) in frame F, with a time budget on the loop clock. It starts on the
     * first loop no {@link Refusal} applies. A newer request replaces a waiting one.
     */
    public void follow(Path path, double endXM, double endYM, double endHeadingRad, double budgetS) {
        pendingPath = path;
        pendingXM = endXM;
        pendingYM = endYM;
        pendingHeadingRad = endHeadingRad;
        pendingBudgetS = budgetS;
    }

    /** Drops a waiting request and stops following (zero power from the next loop). */
    public void stop() {
        pendingPath = null;
        if (active && !failed) {
            try {
                follower.stop();
            } catch (RuntimeException | LinkageError e) {
                fail(e);
            }
        }
        active = false;
        targetValid = false;
        leg.clear();
    }

    @Override
    public void step(Inputs in, RobotState state, LoopContext ctx, DriveOutputs out) {
        if (failed) {
            if (!failureReported) {
                failureReported = true;
                throw new IllegalStateException("Pedro failed: " + failure);
            }
            sticks.step(in, state, ctx, out);
            return;
        }
        try {
            leg.useTuning(state.tuning);
            drivetrain.clearWritten();
            localizer.set(state.pedroXM, state.pedroYM, state.pedroHeadingRad, state.vxMPerS, state.vyMPerS,
                    state.omegaRadPerS);
            if (pendingPath != null) {
                refusal = refusal(in, state);
                if (refusal == Refusal.NONE) {
                    follower.follow(pendingPath);
                    leg.start(pendingXM, pendingYM, pendingHeadingRad, ctx.tS, pendingBudgetS);
                    pendingPath = null;
                    active = true;
                    targetValid = false;
                    pathsStarted++;
                }
            }
            boolean hold = false;
            boolean updated = false;
            if (active && state.loc.driveHold && state.loc.holdLatched) {
                // A hold for the rest of AUTO (G11, 6.6.5): stop the follower and end the leg HELD; exactly 0 power.
                follower.stop();
                active = false;
                leg.held();
                heldStops++;
                holdLoops++;
                hold = true;
                untrustedLoops = 0;
                drivetrain.stop(true);
            } else if (active && (state.loc.driveHold || state.loc.pathBlocked)) {
                // A hold that clears (the START wait, a gate retry, the path block): exactly 0 power with BRAKE, the
                // follower not updated; the path resumes when it clears.
                holdLoops++;
                hold = true;
                untrustedLoops = 0;
                drivetrain.stop(true);
            } else if (active && !state.poseTrusted) {
                // The pose is held (a refused reading): never drive on it. Zero power with BRAKE; stop after too many.
                untrustedLoops++;
                poseHoldLoops++;
                hold = true;
                if (untrustedLoops >= UNTRUSTED_STOP_LOOPS) {
                    follower.stop();
                    active = false;
                    leg.abort();
                    poseStops++;
                    untrustedLoops = 0;
                }
                drivetrain.stop(true);
            } else if (active && ctx.dtS > 0.0) {
                untrustedLoops = 0;
                follower.update(ctx.dtS);
                updated = true;
                leg.update(state.xM, state.yM, state.headingRad, state.vxMPerS, state.vyMPerS, state.omegaRadPerS,
                        ctx.tS);
            } else {
                untrustedLoops = 0;
                drivetrain.stop(true);
            }
            headingTerms(updated, ctx.dtS);
            if (hold) {
                out.setAll(0.0, 0.0, 0.0, 0.0, DriveOutputs.Source.POSE_HOLD);
            } else if (drivetrain.nanThisLoop) {
                // Pedro produced a NaN: the shim zeroed all four; the guard's setter latches DRIVE_NAN with source PEDRO.
                out.setAll(Double.NaN, Double.NaN, Double.NaN, Double.NaN, DriveOutputs.Source.PEDRO);
            } else {
                double[] p = drivetrain.power;
                out.setAll(p[PedroDrivetrainShim.FL], p[PedroDrivetrainShim.BL], p[PedroDrivetrainShim.FR],
                        p[PedroDrivetrainShim.BR], active ? DriveOutputs.Source.PEDRO : DriveOutputs.Source.NONE);
            }
            out.brake = true; // BRAKE is the drive's zero-power behavior; Pedro's FLOAT request is not mirrored
            if (!kinetic.isCompetitionMode() && ctx.tS - lastAdapterS >= ADAPTER_PERIOD_S - 1e-9) {
                kinetic.pedroAdapter(follower);
                lastAdapterS = ctx.tS;
                adapterCalls++;
            }
        } catch (RuntimeException | LinkageError e) {
            fail(e);
            failureReported = true;
            throw e; // PhaseGuard: PHASE_DRIVE (logged once), zero drive this loop, sticks-only after
        }
    }

    private Refusal refusal(Inputs in, RobotState state) {
        if (state.matchPhase != MatchInputs.Phase.RUNNING) {
            return Refusal.NOT_RUNNING;
        }
        if (!in.odometry.connected || in.odometry.status != OdometryInputs.Status.READY) {
            return Refusal.NOT_READY;
        }
        if (!state.poseValid) {
            return Refusal.POSE_NOT_SEEDED;
        }
        if (state.poseSeededThisLoop) {
            return Refusal.SEED_LOOP;
        }
        if (!state.poseTrusted) {
            return Refusal.NOT_READY; // READY, but this loop's reading was refused (not finite): the pose is held
        }
        if (state.loc.driveHold || !state.pathStartAllowed) {
            return Refusal.HOLD; // the AUTO hold, the START assert, or the heading gate (G11)
        }
        if (state.loc.pathBlocked) {
            return Refusal.UNTRUSTED; // 6.2, 6.6.7: the Pinpoint is unreliable or lost, trust is not back, or SUSPECT
        }
        return Refusal.NONE;
    }

    /**
     * The SpinWatchdog terms of this loop: Foresight's heading error and the path's asked-for turn (0 when idle or not
     * updated this loop). Reads only the follower's cached fields (no allocation).
     */
    private void headingTerms(boolean updated, double dtS) {
        if (!active) {
            headingErrorRad = 0.0;
            pathTurnRadPerS = 0.0;
            targetValid = false;
            return;
        }
        if (!updated || !(algorithm instanceof Foresight)) {
            pathTurnRadPerS = 0.0;
            return;
        }
        Pose target = algorithm.closestPose();
        double err = ((Foresight) algorithm).headingError();
        headingErrorRad = err == err ? err : 0.0;
        double rate = 0.0;
        if (target != null) {
            double h = target.heading();
            if (targetValid && dtS > 0.0) {
                rate = Math.abs(Angles.error(lastTargetHeadingRad, h)) / dtS;
            }
            lastTargetHeadingRad = h;
            targetValid = true;
        }
        pathTurnRadPerS = rate + Math.abs(headingErrorRad) / PATH_TURN_TAU_S;
    }

    private void fail(Throwable e) {
        failed = true;
        active = false;
        pendingPath = null;
        refusal = Refusal.FAILED;
        failure = e.getClass().getSimpleName() + ": " + e.getMessage();
    }

    /** A Pedro exception happened; the step is sticks-only for the rest of the OpMode. */
    public boolean failed() {
        return failed;
    }

    /** What the failure was ("" when none). */
    public String failure() {
        return failure;
    }

    /** Why the waiting path has not started (NONE once it started or when nothing waits). */
    public Refusal refusal() {
        return pendingPath == null && refusal != Refusal.FAILED ? Refusal.NONE : refusal;
    }

    /** A path request is waiting. */
    public boolean pending() {
        return pendingPath != null;
    }

    /** A path was started and the follower runs (following, then holding the end). */
    public boolean active() {
        return active;
    }

    /** The current leg's state ({@link LegEnd}). */
    public LegEnd.State legState() {
        return leg.state();
    }

    /** Loops an active path held zero power on an untrusted pose. */
    public long poseHoldLoops() {
        return poseHoldLoops;
    }

    /** Paths stopped after {@link #UNTRUSTED_STOP_LOOPS} untrusted loops in a row. */
    public long poseStops() {
        return poseStops;
    }

    @Override
    public boolean following() {
        return active;
    }

    @Override
    public double headingErrorRad() {
        return headingErrorRad;
    }

    @Override
    public double pathTurnRadPerS() {
        return pathTurnRadPerS;
    }

    /** Paths stopped by a hold that lasts for the rest of AUTO (each leg ended HELD). */
    public long heldStops() {
        return heldStops;
    }

    /** Loops an active path held exactly 0 power on the localizer's drive hold. */
    public long holdLoops() {
        return holdLoops;
    }

    /** Paths started in this OpMode. */
    public long pathsStarted() {
        return pathsStarted;
    }

    /** Kinetic Pedro adapter calls made. */
    public long adapterCalls() {
        return adapterCalls;
    }

    /** NaN or infinite drive commands Pedro produced (each written as 0 by the guard). */
    public int pedroNanCount() {
        return drivetrain.nanCount;
    }

    /** Pose writes and resets Pedro asked the localizer for (recorded only; the device is never written). */
    public int localizerRequests() {
        return localizer.poseRequests + localizer.resetRequests;
    }
}
