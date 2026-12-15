package org.firstinspires.ftc.teamcode.sim;

import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.core.KineticPort;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.drive.DriveStep;
import org.firstinspires.ftc.teamcode.drive.LegEnd;
import org.firstinspires.ftc.teamcode.drive.PedroBridge;
import org.firstinspires.ftc.teamcode.io.DriveOutputs;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.io.MatchInputs;

/**
 * The M1 square as a drive step (M1-PLAN.md 6.2, the golden log {@code g00}): the four legs of
 * {@link Scenarios#driveSquare} sequenced <em>inside</em> the loop, so every decision (when a leg starts, when it ended)
 * comes from what the robot read that loop and replay repeats it from the log alone. A leg starts on the
 * {@link #START_LOOP}th RUNNING loop (after the staggered enables); each next leg starts on the first loop that finds
 * the last one ARRIVED or TIMED_OUT ({@link LegEnd}, never {@code isBusy()}); after the fourth the bridge holds.
 * Test code (it builds Pedro paths, so it lives in the {@code sim} package, the Pedro seam's test side).
 */
public final class SquareRoute implements DriveStep {
    /** The RUNNING loop (counted from 1) whose drive step requests the first leg. */
    public static final long START_LOOP = 4;

    public final PedroBridge bridge;
    private final boolean repeat;
    private final double[][] corners;
    private final LegEnd.State[] ends = new LegEnd.State[4];
    private int leg = -1;
    private long legsStarted;

    /** One lap (the golden). */
    public SquareRoute(KineticPort kinetic) {
        this(kinetic, false);
    }

    /** {@code repeat}: lap after lap, never done (the allocation test's long driving window). */
    public SquareRoute(KineticPort kinetic, boolean repeat) {
        bridge = new PedroBridge(kinetic);
        this.repeat = repeat;
        double x0 = Scenarios.SQUARE_X0;
        double y0 = Scenarios.SQUARE_Y0;
        double s = Scenarios.SQUARE_SIDE_M;
        corners = new double[][] {{x0, y0}, {x0 + s, y0}, {x0 + s, y0 + s}, {x0, y0 + s}, {x0, y0}};
    }

    @Override
    public void step(Inputs in, RobotState state, LoopContext ctx, DriveOutputs out) {
        if (state.matchPhase == MatchInputs.Phase.RUNNING && state.loopsSinceStart >= START_LOOP && leg < 4) {
            if (leg < 0) {
                start(0);
            } else if (!bridge.pending()) {
                LegEnd.State s = bridge.legState();
                if (s == LegEnd.State.ARRIVED || s == LegEnd.State.TIMED_OUT) {
                    ends[leg] = s;
                    if (leg < 3) {
                        start(leg + 1);
                    } else if (repeat) {
                        start(0);
                    } else {
                        leg = 4;
                    }
                }
            }
        }
        bridge.step(in, state, ctx, out);
    }

    private void start(int k) {
        leg = k;
        legsStarted++;
        Path p = PedroRig.line(corners[k][0], corners[k][1], 0.0, corners[k + 1][0], corners[k + 1][1], 0.0);
        bridge.follow(p, corners[k + 1][0], corners[k + 1][1], 0.0, Scenarios.LEG_BUDGET_S);
    }

    /** Legs requested so far (each is one Pedro path start). */
    public long legsStarted() {
        return legsStarted;
    }

    /** True once the fourth leg ended. */
    public boolean done() {
        return leg >= 4;
    }

    /** The leg being driven (0 to 3), -1 before the first, 4 after the last. */
    public int leg() {
        return leg;
    }

    /** How leg {@code k} ended (null while it runs or before it starts). */
    public LegEnd.State end(int k) {
        return ends[k];
    }

    @Override
    public boolean following() {
        return bridge.following();
    }

    @Override
    public double headingErrorRad() {
        return bridge.headingErrorRad();
    }

    @Override
    public double pathTurnRadPerS() {
        return bridge.pathTurnRadPerS();
    }
}
