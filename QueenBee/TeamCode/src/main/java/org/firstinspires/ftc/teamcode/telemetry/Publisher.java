package org.firstinspires.ftc.teamcode.telemetry;

import org.firstinspires.ftc.teamcode.config.Topics;
import org.firstinspires.ftc.teamcode.core.KineticPort;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.core.LoopTimer;
import org.firstinspires.ftc.teamcode.core.PortedFrom;
import org.firstinspires.ftc.teamcode.core.TxCounter;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.shot.FireReasons;
import org.firstinspires.ftc.teamcode.shot.ShotSolution;

/**
 * Step 15 (ARCHITECTURE.md 5.1, 6.1): rotating slices, one IO inputs group per loop through
 * {@link KineticPort#inputs} (names from {@link Topics#inputsGroup}), plus the {@code Loop/*} group every loop. It does
 * not check competition mode itself: every {@code Kinetic.inputs} call is already a no-op there (Kinetic's own check),
 * so the match path allocates nothing from it. It never calls {@code Kinetic.loop()} ({@code Robot} does, once, last).
 * Replaces the skeleton's {@code SnapshotPublisher}; the subsystem and game topics come back with their classes (M3 to
 * M6). M4 adds the shot step's two records every loop ({@link #publishShot}); the 3D arc topic needs an array put and
 * is an M8 handoff (G24).
 */
@PortedFrom("skeleton:logic/telemetry/SnapshotPublisher.java")
public final class Publisher {
    private final KineticPort kinetic;
    private final LoopStats loop = new LoopStats();
    private int next;

    public Publisher(KineticPort kinetic) {
        this.kinetic = kinetic;
    }

    /** Publishes this loop's slice and the loop group. */
    public void publish(Inputs in, LoopContext ctx, LoopTimer timer, TxCounter tx) {
        int g = next;
        next = (next + 1) % Inputs.GROUPS;
        kinetic.inputs(Topics.inputsGroup(g), in.group(g));
        loop.fill(ctx, timer, tx);
        kinetic.inputs(Topics.LOOP, loop);
    }

    /**
     * The shot step's solution and fire-gate record ({@code Shot/Solution}, {@code Shot/Fire}): the same objects
     * {@code RobotState} holds, published as Kinetic inputs groups (a no-op in competition mode, Kinetic's own check).
     */
    public void publishShot(ShotSolution solution, FireReasons fire) {
        kinetic.inputs(Topics.SHOT_SOLUTION, solution);
        kinetic.inputs(Topics.SHOT_FIRE, fire);
    }

    /** The group the next {@link #publish} sends. */
    public int nextGroup() {
        return next;
    }

    /** A new OpMode starts the rotation at group 0. */
    public void reset() {
        next = 0;
    }

    /** The loop group object (tests). */
    LoopStats loopStats() {
        return loop;
    }
}
