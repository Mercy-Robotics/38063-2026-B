package org.firstinspires.ftc.teamcode;

import org.firstinspires.ftc.teamcode.config.TuningShadow;
import org.firstinspires.ftc.teamcode.core.ComputeWorker;
import org.firstinspires.ftc.teamcode.drive.DriveStep;
import org.firstinspires.ftc.teamcode.drive.SticksDrive;
import org.firstinspires.ftc.teamcode.logging.InputRecorder;
import org.firstinspires.ftc.teamcode.shot.ShotSurfaceRebuild;
import org.firstinspires.ftc.teamcode.shot.ShotSurfaceSource;
import org.firstinspires.ftc.teamcode.superstructure.RequestSource;
import org.firstinspires.ftc.teamcode.superstructure.SuperStep;
import org.firstinspires.ftc.teamcode.teleop.TeleOpProgram;
import org.firstinspires.ftc.teamcode.world.WorldStep;

/**
 * What {@link Robot} runs at steps 4, 7, 9, 10, 11, and 14 (G7): a {@link RequestSource} (step 7, default
 * {@link RequestSource#NONE}: nothing asked, the goal IDLE), a {@link SuperStep} (steps 9 and 11, default
 * {@link SuperStep#NONE}: every mechanism output stays at its safe default), a {@link DriveStep} (default
 * {@link SticksDrive}, also the fallback), and an {@link InputRecorder} (default none). SIM plugs in {@code PedroBridge}
 * as the drive step; LOG plugs in {@code InputLog} as the recorder; the production wiring is {@code RobotFactory}
 * (M5: the TeleOp program and the superstructure). Immutable; {@code with...} returns a copy.
 * <p>
 * The shot step's setup (M4, step 8): where the committed surfaces come from ({@link ShotSurfaceSource}, default
 * {@link ShotSurfaceSource#NONE}: no surface, MANUAL preset only), the {@link ComputeWorker} for practice rebuilds
 * (default null: no practice rebuild, the committed surfaces stay and a changed surface input shows the "not applied"
 * WARNING; the robot's OpMode passes a threaded one, starts it at INIT, and {@code Robot.stop} stops it), whether
 * {@code Robot} may make an inline worker and run one rebuild chunk per loop on the loop thread at step 12
 * ({@link #inlineRebuild}, default false: the sim's {@code MatchRunner} sets it; one chunk is one surface row, far over a
 * hub loop's budget, so the robot never does), and the process-wide rebuild {@link ShotSurfaceRebuild.Carry} (default
 * null: a fresh one, no resume across OpModes). Replay always gets an inline worker that never runs (the swaps come from
 * the log).
 * <p>
 * M5 (CORE phase B): the TeleOp program ({@link #teleop}, default null: no TeleOp feedback; when set, {@code Robot}
 * runs its rumble and LED after step 9 and hands its dock facts to the superstructure before step 9), and the tuning
 * view the hooks were built on ({@link #tuning}, default null: {@code Robot} makes its own; the TeleOp program and the
 * superstructure must read the same view {@code Robot} diffs at step 3, so {@code RobotFactory} passes one shadow to
 * both). The M1 {@code core/IntentSource} is retired: step 7 is the {@link RequestSource}.
 * <p>
 * AUTONOMY.md 3: the step 6 world model ({@link #world}, default {@link WorldStep#NONE}: an empty world), run after the
 * game model on every loop, INIT included.
 */
public final class RobotHooks {
    /** Step 7's request source (M5). */
    public final RequestSource requests;
    public final DriveStep drive;
    public final InputRecorder recorder;
    public final ShotSurfaceSource shotSurfaces;
    /** Null: no worker, unless {@link #inlineRebuild} (or replay) makes an inline one. */
    public final ComputeWorker worker;
    /** With no {@link #worker}: make an inline worker and run its chunks on the loop thread (sim only). */
    public final boolean inlineRebuild;
    /** Null: a fresh carry. */
    public final ShotSurfaceRebuild.Carry shotCarry;
    /** Steps 9 and 11 (M5). */
    public final SuperStep superstructure;
    /** The TeleOp program (feedback after step 9, the dock facts before it), or null. */
    public final TeleOpProgram teleop;
    /** The tuning view {@code Robot} diffs at step 3, or null (a fresh one). */
    public final TuningShadow tuning;
    /** Step 6's world model (AUTONOMY.md 3). */
    public final WorldStep world;

    /** The safe defaults: no requests, no superstructure, sticks drive, no recorder, no shot surfaces. */
    public RobotHooks() {
        this(null, null, null);
    }

    /** Any null takes its default. */
    public RobotHooks(RequestSource requests, DriveStep drive, InputRecorder recorder) {
        this(requests, drive, recorder, null, null, null, false);
    }

    /** Any null takes its default. */
    public RobotHooks(RequestSource requests, DriveStep drive, InputRecorder recorder, ShotSurfaceSource shotSurfaces,
                      ComputeWorker worker, ShotSurfaceRebuild.Carry shotCarry) {
        this(requests, drive, recorder, shotSurfaces, worker, shotCarry, false);
    }

    /** Any null takes its default. */
    public RobotHooks(RequestSource requests, DriveStep drive, InputRecorder recorder, ShotSurfaceSource shotSurfaces,
                      ComputeWorker worker, ShotSurfaceRebuild.Carry shotCarry, boolean inlineRebuild) {
        this(requests, drive, recorder, shotSurfaces, worker, shotCarry, inlineRebuild, null, null, null);
    }

    /** Any null takes its default. */
    public RobotHooks(RequestSource requests, DriveStep drive, InputRecorder recorder, ShotSurfaceSource shotSurfaces,
                      ComputeWorker worker, ShotSurfaceRebuild.Carry shotCarry, boolean inlineRebuild,
                      SuperStep superstructure, TeleOpProgram teleop, TuningShadow tuning) {
        this(requests, drive, recorder, shotSurfaces, worker, shotCarry, inlineRebuild, superstructure, teleop, tuning,
                null);
    }

    /** Any null takes its default. */
    public RobotHooks(RequestSource requests, DriveStep drive, InputRecorder recorder, ShotSurfaceSource shotSurfaces,
                      ComputeWorker worker, ShotSurfaceRebuild.Carry shotCarry, boolean inlineRebuild,
                      SuperStep superstructure, TeleOpProgram teleop, TuningShadow tuning, WorldStep world) {
        this.requests = requests != null ? requests : RequestSource.NONE;
        this.drive = drive != null ? drive : new SticksDrive();
        this.recorder = recorder != null ? recorder : InputRecorder.NONE;
        this.shotSurfaces = shotSurfaces != null ? shotSurfaces : ShotSurfaceSource.NONE;
        this.worker = worker;
        this.shotCarry = shotCarry;
        this.inlineRebuild = inlineRebuild;
        this.superstructure = superstructure != null ? superstructure : SuperStep.NONE;
        this.teleop = teleop;
        this.tuning = tuning;
        this.world = world != null ? world : WorldStep.NONE;
    }

    public RobotHooks withRequests(RequestSource r) {
        return new RobotHooks(r, drive, recorder, shotSurfaces, worker, shotCarry, inlineRebuild, superstructure, teleop, tuning, world);
    }

    public RobotHooks withDrive(DriveStep d) {
        return new RobotHooks(requests, d, recorder, shotSurfaces, worker, shotCarry, inlineRebuild, superstructure,
                teleop, tuning, world);
    }

    public RobotHooks withRecorder(InputRecorder r) {
        return new RobotHooks(requests, drive, r, shotSurfaces, worker, shotCarry, inlineRebuild, superstructure, teleop, tuning, world);
    }

    public RobotHooks withShotSurfaces(ShotSurfaceSource s) {
        return new RobotHooks(requests, drive, recorder, s, worker, shotCarry, inlineRebuild, superstructure, teleop, tuning, world);
    }

    public RobotHooks withWorker(ComputeWorker w) {
        return new RobotHooks(requests, drive, recorder, shotSurfaces, w, shotCarry, inlineRebuild, superstructure,
                teleop, tuning, world);
    }

    public RobotHooks withInlineRebuild(boolean on) {
        return new RobotHooks(requests, drive, recorder, shotSurfaces, worker, shotCarry, on, superstructure, teleop, tuning, world);
    }

    public RobotHooks withShotCarry(ShotSurfaceRebuild.Carry c) {
        return new RobotHooks(requests, drive, recorder, shotSurfaces, worker, c, inlineRebuild, superstructure, teleop, tuning, world);
    }

    public RobotHooks withSuperstructure(SuperStep s) {
        return new RobotHooks(requests, drive, recorder, shotSurfaces, worker, shotCarry, inlineRebuild, s, teleop, tuning, world);
    }

    /** The TeleOp program: its request source (step 7) and drive step (step 10) too, and the view it was built on. */
    public RobotHooks withTeleOp(TeleOpProgram p, TuningShadow view) {
        return new RobotHooks(p.requestSource(), p.driveStep(), recorder, shotSurfaces, worker, shotCarry,
                inlineRebuild, superstructure, p, view, world);
    }

    /** The step 6 world model (null: {@link WorldStep#NONE}). */
    public RobotHooks withWorld(WorldStep w) {
        return new RobotHooks(requests, drive, recorder, shotSurfaces, worker, shotCarry, inlineRebuild, superstructure,
                teleop, tuning, w);
    }

    public RobotHooks withTuning(TuningShadow t) {
        return new RobotHooks(requests, drive, recorder, shotSurfaces, worker, shotCarry, inlineRebuild, superstructure,
                teleop, t, world);
    }
}
