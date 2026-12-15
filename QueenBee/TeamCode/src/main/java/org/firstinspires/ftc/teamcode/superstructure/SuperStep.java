package org.firstinspires.ftc.teamcode.superstructure;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.io.Outputs;

/**
 * The superstructure's two loop steps (ARCHITECTURE.md 5.1; M5-PLAN.md 3.1): {@link #update} at step 9, after the safe
 * defaults and the localization requests, reads {@link Requests} and the inputs, runs the rule guards, the degraded
 * modes, the sub-machines, the interlocks, and the clearance clamps, and writes {@link RobotState#sup} and the mechanism
 * setpoints; {@link #mechanisms} at step 11 runs the mechanism controllers into {@code out} with the measured,
 * uncapped {@code dt}. SUPER's {@code Superstructure} implements it; {@link #NONE} keeps the safe defaults.
 */
public interface SuperStep {
    /** Step 9: goals to sub-machine states and setpoints; fills {@code state.sup}. */
    void update(Inputs in, RobotState state, Requests req, LoopContext ctx, Outputs out);

    /** Step 11: the mechanism controllers' outputs. */
    void mechanisms(Inputs in, RobotState state, LoopContext ctx, Outputs out);

    /** Does nothing: every mechanism output stays at step 9's safe default. */
    SuperStep NONE = new SuperStep() {
        @Override
        public void update(Inputs in, RobotState state, Requests req, LoopContext ctx, Outputs out) {
        }

        @Override
        public void mechanisms(Inputs in, RobotState state, LoopContext ctx, Outputs out) {
        }
    };
}
