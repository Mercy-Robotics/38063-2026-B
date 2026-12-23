package org.firstinspires.ftc.teamcode.superstructure;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.io.Outputs;

/** The superstructure's two loop steps. */
public interface SuperStep {
    /** Step 9: goals to machine states and setpoints; fills {@code state.sup}. */
    void update(Inputs in, RobotState state, Requests req, LoopContext ctx, Outputs out);

    /** Step 11: the mechanism controllers' outputs. */
    void mechanisms(Inputs in, RobotState state, LoopContext ctx, Outputs out);

    /** Keeps every output at its safe default. */
    SuperStep NONE = new SuperStep() {
        @Override
        public void update(Inputs in, RobotState state, Requests req, LoopContext ctx, Outputs out) {
        }

        @Override
        public void mechanisms(Inputs in, RobotState state, LoopContext ctx, Outputs out) {
        }
    };
}
