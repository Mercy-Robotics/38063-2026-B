package org.firstinspires.ftc.teamcode.telemetry;

import org.firstinspires.ftc.teamcode.config.Topics;
import org.firstinspires.ftc.teamcode.core.KineticPort;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.core.LoopTimer;
import org.firstinspires.ftc.teamcode.core.TxCounter;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.shot.FireReasons;
import org.firstinspires.ftc.teamcode.shot.ShotSolution;

/**
 * Publishes one IO inputs group per loop in turn, the {@code Loop/*} group, and the shot records. Kinetic's own check
 * makes every call a no-op in competition mode.
 */
public final class Publisher {
    private final KineticPort kinetic;
    private final LoopStats loop = new LoopStats();
    private int next;

    public Publisher(KineticPort kinetic) {
        this.kinetic = kinetic;
    }

    public void publish(Inputs in, LoopContext ctx, LoopTimer timer, TxCounter tx) {
        int g = next;
        next = (next + 1) % Inputs.GROUPS;
        kinetic.inputs(Topics.inputsGroup(g), in.group(g));
        loop.fill(ctx, timer, tx);
        kinetic.inputs(Topics.LOOP, loop);
    }

    public void publishShot(ShotSolution solution, FireReasons fire) {
        kinetic.inputs(Topics.SHOT_SOLUTION, solution);
        kinetic.inputs(Topics.SHOT_FIRE, fire);
    }

    /** For tests. */
    LoopStats loopStats() {
        return loop;
    }
}
