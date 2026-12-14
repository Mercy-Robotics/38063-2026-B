package org.firstinspires.ftc.teamcode.core;

/** The 17 steps of one loop, in order (ARCHITECTURE.md 5.1). {@code UpdateOrderTest} holds the order. */
public enum LoopSection {
    /** 1 Clock read once: t, dt, loop index, last loop time ({@link DtGuard}). */
    CLOCK,
    /** 2 Bulk cache clear on both hubs (MANUAL; {@code HubIO.beginLoop}). */
    BULK_CLEAR,
    /** 3 Read phase: every IO in a fixed order, then timing, tuning diff, and worker copy. */
    READ,
    /** 4 {@code InputRecorder.recordInputs}. */
    RECORD_INPUTS,
    /** 5 Fusion: pose state and pose views (M1: odometry only). */
    FUSION,
    /** 6 Game model: phase, HIVE, FLOWERs, rule guards, health. */
    GAME_MODEL,
    /** 7 Intent: bindings (TeleOp) or the task executor (AUTO). */
    INTENT,
    /** 8 Shot solve and fire gate. */
    SHOT,
    /** 9 Superstructure: safe defaults, goal overrides, interlocks, clearance clamps. */
    SUPERSTRUCTURE,
    /** 10 Drive: Pedro follower or TeleOp mixer, accel caps last. */
    DRIVE,
    /** 11 Mechanism controllers. */
    MECHANISMS,
    /** 12 Post worker requests (events only). */
    WORKER_POST,
    /** 13 Write phase: cached writes, one slow write at most. */
    WRITE,
    /** 14 {@code InputRecorder.recordOutputs}. */
    RECORD_OUTPUTS,
    /** 15 Publish slices, Driver Station text, LED on change. */
    PUBLISH,
    /** 16 {@code Kinetic.loop} once, last. */
    KINETIC_LOOP,
    /** 17 {@link LoopTimer}: section times, overrun record. */
    LOOP_TIMER;

    /** The design's 1-based step number. */
    public int step() {
        return ordinal() + 1;
    }
}
