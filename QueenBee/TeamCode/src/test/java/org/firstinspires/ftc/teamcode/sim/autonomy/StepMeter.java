package org.firstinspires.ftc.teamcode.sim.autonomy;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.drive.DriveStep;
import org.firstinspires.ftc.teamcode.io.DriveOutputs;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.logging.AllocMeter;
import org.firstinspires.ftc.teamcode.superstructure.RequestSource;
import org.firstinspires.ftc.teamcode.superstructure.Requests;

/**
 * Times and meters steps 7 (the request source) and 10 (the drive step) of a sim run, per loop: the wall time of both
 * together and the bytes both allocated ({@link AllocMeter}, the meter's own cost removed). The wrapped calls run
 * through preallocated runnables, so the meter adds no allocation of its own. Recording starts at {@link #arm}.
 */
final class StepMeter {
    private final AllocMeter alloc;
    final long[] ns;
    final long[] bytes;
    int loops;
    private boolean armed;
    private long stepNs;
    private long stepBytes;

    private RequestSource reqDelegate;
    private Inputs reqIn;
    private RobotState reqState;
    private LoopContext reqCtx;
    private Requests reqOut;
    private final Runnable reqRun = () -> {
        long t0 = System.nanoTime();
        reqDelegate.update(reqIn, reqState, reqCtx, reqOut);
        stepNs += System.nanoTime() - t0;
    };

    private DriveStep driveDelegate;
    private Inputs driveIn;
    private RobotState driveState;
    private LoopContext driveCtx;
    private DriveOutputs driveOut;
    private final Runnable driveRun = () -> {
        long t0 = System.nanoTime();
        driveDelegate.step(driveIn, driveState, driveCtx, driveOut);
        stepNs += System.nanoTime() - t0;
    };

    /** {@code alloc}: the allocation meter (null: time only). Room for {@code maxLoops} recorded loops. */
    StepMeter(AllocMeter alloc, int maxLoops) {
        this.alloc = alloc;
        ns = new long[maxLoops];
        bytes = new long[maxLoops];
    }

    /** Recording on from the next loop. */
    void arm() {
        armed = true;
    }

    RequestSource requests(RequestSource d) {
        reqDelegate = d;
        return (in, state, ctx, out) -> {
            reqIn = in;
            reqState = state;
            reqCtx = ctx;
            reqOut = out;
            stepNs = 0L;
            stepBytes = alloc != null ? alloc.measure(reqRun) : run(reqRun);
        };
    }

    DriveStep drive(DriveStep d) {
        driveDelegate = d;
        return new DriveStep() {
            @Override
            public void step(Inputs in, RobotState state, LoopContext ctx, DriveOutputs out) {
                driveIn = in;
                driveState = state;
                driveCtx = ctx;
                driveOut = out;
                stepBytes += alloc != null ? alloc.measure(driveRun) : run(driveRun);
                if (armed && loops < ns.length) {
                    ns[loops] = stepNs;
                    bytes[loops] = stepBytes;
                    loops++;
                }
            }

            @Override
            public boolean following() {
                return driveDelegate.following();
            }

            @Override
            public double headingErrorRad() {
                return driveDelegate.headingErrorRad();
            }

            @Override
            public double pathTurnRadPerS() {
                return driveDelegate.pathTurnRadPerS();
            }
        };
    }

    private static long run(Runnable r) {
        r.run();
        return 0L;
    }
}
