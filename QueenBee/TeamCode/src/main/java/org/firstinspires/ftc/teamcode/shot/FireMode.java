package org.firstinspires.ftc.teamcode.shot;

/**
 * How the fire gate is asked (SHOT-PHYSICS.md 12.3): the TeleOp modes, the preset hand shot (D-pad up in AUTO_SCORE and
 * AIM_ASSIST, RT in MANUAL), and AUTO. Each has an {@code int} code for the log.
 */
public enum FireMode {
    /** TeleOp auto-fire: confidence and P(make) over their thresholds for 2 loops, volley hysteresis. */
    AUTO_SCORE(0),
    /** TeleOp RT held: hard gates plus P(make) over the assist threshold. */
    AIM_ASSIST(1),
    /** TeleOp MANUAL: RT fires the preset (the hand shot's gates). */
    MANUAL(2),
    /** The preset hand shot: rule and safety gates plus NO_RECENT_FIX only (SHOT-PHYSICS.md 12.3, A12). */
    HAND_SHOT(3),
    /** AUTO (both planner modes): the task's minimum P(make). */
    AUTO(4);

    /** The log code. */
    public final int code;

    FireMode(int code) {
        this.code = code;
    }

    /** The mode of a log code, or null. */
    public static FireMode of(int code) {
        switch (code) {
            case 0:
                return AUTO_SCORE;
            case 1:
                return AIM_ASSIST;
            case 2:
                return MANUAL;
            case 3:
                return HAND_SHOT;
            case 4:
                return AUTO;
            default:
                return null;
        }
    }

    /** True for the modes that fire on the preset with only the hand-shot gates (MANUAL and HAND_SHOT). */
    public boolean isPreset() {
        return this == MANUAL || this == HAND_SHOT;
    }
}
