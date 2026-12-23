package org.firstinspires.ftc.teamcode.core;

/** The 17 steps of one loop, in order. */
public enum LoopSection {
    /** Clock read once. */
    CLOCK,
    /** Bulk cache clear on both hubs. */
    BULK_CLEAR,
    /** Every IO in a fixed order, then timing, the tuning diff, and the worker copy. */
    READ,
    RECORD_INPUTS,
    /** Pose state and pose views. */
    FUSION,
    /** Match phase, then the world model. */
    GAME_MODEL,
    /** Driver bindings (TeleOp) or the task executor (AUTO). */
    INTENT,
    /** Shot solve and fire gate. */
    SHOT,
    /** Safe defaults, goals, interlocks, and clearance clamps. */
    SUPERSTRUCTURE,
    /** Path follower or TeleOp mixer; accel caps last. */
    DRIVE,
    MECHANISMS,
    /** Inline worker chunks (sim only). */
    WORKER_POST,
    /** Cached writes, then at most one slow write. */
    WRITE,
    RECORD_OUTPUTS,
    PUBLISH,
    KINETIC_LOOP,
    LOOP_TIMER;

    /** The 1-based step number. */
    public int step() {
        return ordinal() + 1;
    }
}
