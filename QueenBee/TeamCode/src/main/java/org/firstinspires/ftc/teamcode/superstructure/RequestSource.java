package org.firstinspires.ftc.teamcode.superstructure;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.io.Inputs;

/**
 * Step 7: what the driver, an assist, the forced park, or an AUTO task asks for this loop. {@code out} is already
 * cleared.
 */
public interface RequestSource {
    void update(Inputs in, RobotState state, LoopContext ctx, Requests out);

    RequestSource NONE = new RequestSource() {
        @Override
        public void update(Inputs in, RobotState state, LoopContext ctx, Requests out) {
        }
    };
}
