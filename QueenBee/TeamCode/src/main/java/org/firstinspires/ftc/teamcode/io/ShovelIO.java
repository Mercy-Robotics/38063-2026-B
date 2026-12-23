package org.firstinspires.ftc.teamcode.io;

/**
 * The FLOWER shovel: full robot width on front-corner pivots, one servo (EH servo 0) and its feedback (EH analog 0).
 * FLOWER only, never a floor scoop: no floor pose exists in any shovel class ({@code ShovelOwnerTest}).
 */
public interface ShovelIO extends LoggedDevice<ShovelInputs, ShovelOutputs> {
    /** One servo on one shaft through both pivots [VERIFY SHOVEL-v2]. */
    int CHANNELS = 1;
}
