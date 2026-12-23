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
 * The Pedro drive step: the one owner of Pedro's follower and the only {@code drive} class that imports Pedro.
 * <ul>
 * <li>It updates the follower with the logged loop dt; {@code follower.update()} without one reads the wall clock and
 * would not replay.</li>
 * <li>While the pose is not trusted, or the localizer holds the drive, the path is frozen at exactly zero power. It
 * resumes when that clears, or stops after {@link #UNTRUSTED_STOP_LOOPS} untrusted loops or on a hold that lasts for
 * the rest of AUTO.</li>
 * <li>The zero-power behavior stays BRAKE; Pedro's FLOAT requests are not passed on.</li>
 * <li>After a Pedro exception the step is sticks-only for the rest of the OpMode.</li>
 * </ul>
 */
public final class PedroBridge implements DriveStep {
    /**
     * Foresight settings in Pedro units (inches, seconds): a starting point to retune on Queen Bee with Pedro's tuners.
     */
    private static final double BRAKE_KF = 0.014526527017641266;
    private static final double COAST_KF = 0.017090031785460313;
    private static final double FORWARD_BRAKE_LINEAR = 0.08545190171248285;
    private static final double FORWARD_BRAKE_QUADRATIC = 7.867748276082713E-4;
    private static final double FORWARD_DECEL_IPS2 = 31.244187272286222;
    private static final double FORWARD_KP_FAR = 0.21947691209783385;
    private static final double HEADING_BRAKE_LINEAR = 0.04404318438977835;
    private static final double HEADING_BRAKE_QUADRATIC = 0.005062298345053596;
    /** Error (in) where the far gains take over. */
    private static final double KP_SWITCH_IN = 2.5;
    private static final double MAX_BRAKING_POWER = 0.5;
    private static final double MAX_FORWARD_VELOCITY_IPS = 62.965180376536885;
    private static final double MAX_STRAFE_VELOCITY_IPS = 52.76981865144997;
    /** Just under the drive's 0.06 dead zone, so a hold can close the last centimeters. */
    private static final double STATIC_PUSH = 0.055;
    private static final double STRAFE_BRAKE_LINEAR = 0.03776262216454572;
    private static final double STRAFE_BRAKE_QUADRATIC = 0.0016683811214108432;
    private static final double STRAFE_DECEL_IPS2 = 61.53369793155477;
    private static final double STRAFE_KP_FAR = 0.2625500610094982;

    /** Why a requested path has not started yet. */
    public enum Refusal { NONE, NOT_RUNNING, NOT_READY, POSE_NOT_SEEDED, SEED_LOOP, HOLD, UNTRUSTED, FAILED }

    /** The Kinetic Pedro adapter's period. */
    public static final double ADAPTER_PERIOD_S = 0.1;

    /** Untrusted loops in a row that stop a path. */
    public static final int UNTRUSTED_STOP_LOOPS = 5;

    /**
     * The time to close a heading error (s, est): the path asks for at least error / this of turn, so SpinWatchdog does
     * not read a planned turn in place as an unasked one.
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

    public PedroBridge(KineticPort kinetic) {
        this(kinetic, foresightConfig());
    }

    public PedroBridge(KineticPort kinetic, ForesightConfig config) {
        this.kinetic = kinetic != null ? kinetic : KineticPort.NONE;
        this.follower = newFollower(localizer, drivetrain, config);
        this.algorithm = follower.algorithm();
    }

    /** No hardware map: Pedro's {@code PinpointLocalizer} and {@code Mecanum} are never built. */
    public static Follower newFollower(PedroLocalizerShim localizer, PedroDrivetrainShim drivetrain,
                                       ForesightConfig config) {
        return new Follower(localizer, drivetrain, new Foresight(config));
    }

    public static ForesightConfig foresightConfig() {
        return new ForesightConfig(PedroBridge::applyTuning);
    }

    /**
     * Read once, when the follower is built. Proportional, static, and feedforward controllers only: Pedro's integral
     * and derivative controllers read the wall clock.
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
     * Requests a path that ends at (x, y, heading) in frame F. It starts on the first loop with no {@link Refusal}; a
     * newer request replaces a waiting one.
     */
    public void follow(Path path, double endXM, double endYM, double endHeadingRad, double budgetS) {
        pendingPath = path;
        pendingXM = endXM;
        pendingYM = endYM;
        pendingHeadingRad = endHeadingRad;
        pendingBudgetS = budgetS;
    }

    /** Drops a waiting request and stops following. */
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
                // a hold for the rest of AUTO
                follower.stop();
                active = false;
                leg.held();
                heldStops++;
                holdLoops++;
                hold = true;
                untrustedLoops = 0;
                drivetrain.stop(true);
            } else if (active && (state.loc.driveHold || state.loc.pathBlocked)) {
                // a hold that clears: the path resumes then
                holdLoops++;
                hold = true;
                untrustedLoops = 0;
                drivetrain.stop(true);
            } else if (active && !state.poseTrusted) {
                // never drive on a held pose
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
                // the shim zeroed all four; NaN here latches DRIVE_NAN with source PEDRO
                out.setAll(Double.NaN, Double.NaN, Double.NaN, Double.NaN, DriveOutputs.Source.PEDRO);
            } else {
                double[] p = drivetrain.power;
                out.setAll(p[PedroDrivetrainShim.FL], p[PedroDrivetrainShim.BL], p[PedroDrivetrainShim.FR],
                        p[PedroDrivetrainShim.BR], active ? DriveOutputs.Source.PEDRO : DriveOutputs.Source.NONE);
            }
            out.brake = true;
            if (!kinetic.isCompetitionMode() && ctx.tS - lastAdapterS >= ADAPTER_PERIOD_S - 1e-9) {
                kinetic.pedroAdapter(follower);
                lastAdapterS = ctx.tS;
                adapterCalls++;
            }
        } catch (RuntimeException | LinkageError e) {
            fail(e);
            failureReported = true;
            throw e; // PhaseGuard logs PHASE_DRIVE and goes sticks-only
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
            return Refusal.NOT_READY; // this loop's reading was refused
        }
        if (state.loc.driveHold || !state.pathStartAllowed) {
            return Refusal.HOLD;
        }
        if (state.loc.pathBlocked) {
            return Refusal.UNTRUSTED;
        }
        return Refusal.NONE;
    }

    /** The SpinWatchdog terms of this loop. Reads only the follower's cached fields. */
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

    public boolean failed() {
        return failed;
    }

    public String failure() {
        return failure;
    }

    /** NONE once the path started or when nothing waits. */
    public Refusal refusal() {
        return pendingPath == null && refusal != Refusal.FAILED ? Refusal.NONE : refusal;
    }

    public boolean pending() {
        return pendingPath != null;
    }

    /** A path was started and the follower runs (following, then holding the end). */
    public boolean active() {
        return active;
    }

    public LegEnd.State legState() {
        return leg.state();
    }

    /** Loops with zero power on an untrusted pose. */
    public long poseHoldLoops() {
        return poseHoldLoops;
    }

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

    public long heldStops() {
        return heldStops;
    }

    public long holdLoops() {
        return holdLoops;
    }

    public long pathsStarted() {
        return pathsStarted;
    }

    public long adapterCalls() {
        return adapterCalls;
    }

    /** Bad drive commands from Pedro, each written as 0. */
    public int pedroNanCount() {
        return drivetrain.nanCount;
    }

    /** Pose writes and resets Pedro asked for; the Pinpoint is never written. */
    public int localizerRequests() {
        return localizer.poseRequests + localizer.resetRequests;
    }
}
