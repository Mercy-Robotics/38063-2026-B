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
 * The pluggable pieces of {@link Robot}. Immutable; {@code with...} returns a copy, and a null piece takes its default.
 */
public final class RobotHooks {
    public final RequestSource requests;
    public final DriveStep drive;
    public final InputRecorder recorder;
    public final ShotSurfaceSource shotSurfaces;
    /** Null: no worker, unless {@link #inlineRebuild} (or replay) makes an inline one. */
    public final ComputeWorker worker;
    /** Runs rebuild chunks on the loop thread. Sim only: one chunk is far over a hub loop's budget. */
    public final boolean inlineRebuild;
    /** Unfinished practice-rebuild rows kept across OpModes; null: a fresh carry. */
    public final ShotSurfaceRebuild.Carry shotCarry;
    public final SuperStep superstructure;
    /** TeleOp feedback and dock facts, or null. */
    public final TeleOpProgram teleop;
    /** The tuning view the pieces read, or null (a fresh one). {@code Robot} must diff this same view. */
    public final TuningShadow tuning;
    public final WorldStep world;

    /** No requests, no superstructure, sticks drive, no recorder, and no shot surfaces. */
    public RobotHooks() {
        this(null, null, null);
    }

    public RobotHooks(RequestSource requests, DriveStep drive, InputRecorder recorder) {
        this(requests, drive, recorder, null, null, null, false, null, null, null, null);
    }

    private RobotHooks(RequestSource requests, DriveStep drive, InputRecorder recorder, ShotSurfaceSource shotSurfaces,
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
        return new RobotHooks(r, drive, recorder, shotSurfaces, worker, shotCarry, inlineRebuild, superstructure,
                teleop, tuning, world);
    }

    public RobotHooks withDrive(DriveStep d) {
        return new RobotHooks(requests, d, recorder, shotSurfaces, worker, shotCarry, inlineRebuild, superstructure,
                teleop, tuning, world);
    }

    public RobotHooks withRecorder(InputRecorder r) {
        return new RobotHooks(requests, drive, r, shotSurfaces, worker, shotCarry, inlineRebuild, superstructure,
                teleop, tuning, world);
    }

    public RobotHooks withShotSurfaces(ShotSurfaceSource s) {
        return new RobotHooks(requests, drive, recorder, s, worker, shotCarry, inlineRebuild, superstructure, teleop,
                tuning, world);
    }

    public RobotHooks withWorker(ComputeWorker w) {
        return new RobotHooks(requests, drive, recorder, shotSurfaces, w, shotCarry, inlineRebuild, superstructure,
                teleop, tuning, world);
    }

    public RobotHooks withInlineRebuild(boolean on) {
        return new RobotHooks(requests, drive, recorder, shotSurfaces, worker, shotCarry, on, superstructure, teleop,
                tuning, world);
    }

    public RobotHooks withShotCarry(ShotSurfaceRebuild.Carry c) {
        return new RobotHooks(requests, drive, recorder, shotSurfaces, worker, c, inlineRebuild, superstructure,
                teleop, tuning, world);
    }

    public RobotHooks withSuperstructure(SuperStep s) {
        return new RobotHooks(requests, drive, recorder, shotSurfaces, worker, shotCarry, inlineRebuild, s, teleop,
                tuning, world);
    }

    /** The TeleOp program with its request source, its drive step, and the view it was built on. */
    public RobotHooks withTeleOp(TeleOpProgram p, TuningShadow view) {
        return new RobotHooks(p.requestSource(), p.driveStep(), recorder, shotSurfaces, worker, shotCarry,
                inlineRebuild, superstructure, p, view, world);
    }

    public RobotHooks withWorld(WorldStep w) {
        return new RobotHooks(requests, drive, recorder, shotSurfaces, worker, shotCarry, inlineRebuild, superstructure,
                teleop, tuning, w);
    }

    public RobotHooks withTuning(TuningShadow t) {
        return new RobotHooks(requests, drive, recorder, shotSurfaces, worker, shotCarry, inlineRebuild, superstructure,
                teleop, t, world);
    }
}
