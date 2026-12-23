package org.firstinspires.ftc.teamcode.config;

import org.firstinspires.ftc.teamcode.core.PortedFrom;

/** Topic names shared by more than one class. Keep them stable: app layouts and recordings use them. */
@PortedFrom("skeleton:logic/telemetry/Topics.java")
public final class Topics {
    private Topics() {
    }

    /** Pedro's field frame name for pose topics. */
    public static final String FRAME_PEDRO = "pedro";
    /** The sim's true pose; robot code never reads it. */
    public static final String FIELD_TRUTH = "Field/Truth";
    /** Loop health. Kinetic's own Robot/LoopMs topics stay Kinetic's. */
    public static final String LOOP = "Loop";
    public static final String SHOT_SOLUTION = "Shot/Solution";
    public static final String SHOT_FIRE = "Shot/Fire";
    public static final String PLAN_NEXT = "Auto/Plan/Next";
    public static final String TASK_STATUS = "Auto/Task/Status";

    /** In {@code io.Inputs.group} order. */
    private static final String[] INPUTS = {"Hub", "Drive", "Odometry", "Imu", "Turret", "Shooter", "Lift", "Indexer",
            "Intake", "Shovel", "Walls", "Limelight", "Webcam", "Led", "Gamepad", "Match", "Timing", "Tuning", "Worker"};
    /** The same count as {@code io.Inputs.GROUPS}. */
    public static final int INPUTS_GROUPS = INPUTS.length;

    static {
        for (int i = 0; i < INPUTS.length; i++) {
            INPUTS[i] = "Inputs/" + INPUTS[i];
        }
    }

    /** The topic name of inputs group {@code i}. */
    public static String inputsGroup(int i) {
        return INPUTS[i];
    }
}
