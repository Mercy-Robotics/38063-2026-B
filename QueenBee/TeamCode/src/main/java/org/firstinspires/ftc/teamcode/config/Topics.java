package org.firstinspires.ftc.teamcode.config;

/** Kinetic topic names. Keep them stable: layouts and recordings use them. */
public final class Topics {
    private Topics() {
    }

    public static final String FRAME_PEDRO = "pedro";
    /** The sim's true pose; robot code never reads it. */
    public static final String FIELD_TRUTH = "Field/Truth";
    public static final String LOOP = "Loop";
    public static final String SHOT_SOLUTION = "Shot/Solution";
    public static final String SHOT_FIRE = "Shot/Fire";
    public static final String PLAN_NEXT = "Auto/Plan/Next";
    public static final String TASK_STATUS = "Auto/Task/Status";

    /** In the order of the input groups. */
    private static final String[] INPUTS = {"Hub", "Drive", "Odometry", "Imu", "Turret", "Shooter", "Lift", "Indexer",
            "Intake", "Shovel", "Walls", "Limelight", "Webcam", "Led", "Gamepad", "Match", "Timing", "Tuning",
            "Worker", "RearWebcam"};
    public static final int INPUTS_GROUPS = INPUTS.length;

    static {
        for (int i = 0; i < INPUTS.length; i++) {
            INPUTS[i] = "Inputs/" + INPUTS[i];
        }
    }

    public static String inputsGroup(int i) {
        return INPUTS[i];
    }
}
