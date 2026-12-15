package org.firstinspires.ftc.teamcode.superstructure;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.io.Inputs;

/**
 * Step 7 of the loop (ARCHITECTURE.md 5.1; M5-PLAN.md G7): what the driver, an assist, the forced park, or an AUTO task
 * asks for this loop. TeleOp's {@code teleop/DriverIntent} (with {@code ForcedPark}) and AUTO's task executor (M6)
 * implement it. It reads the logged inputs, last loop's {@link RobotState} (the pose, the time, and
 * {@link RobotState#sup}), and the loop time, and writes only {@code out}, which {@code Robot} has cleared. It replaces
 * {@code core/IntentSource}, which could not name {@link RobotState} (retired in CORE phase B).
 */
public interface RequestSource {
    void update(Inputs in, RobotState state, LoopContext ctx, Requests out);

    /** Asks nothing: the goal is the default (IDLE), and no flag is set. */
    RequestSource NONE = new RequestSource() {
        @Override
        public void update(Inputs in, RobotState state, LoopContext ctx, Requests out) {
        }
    };
}
