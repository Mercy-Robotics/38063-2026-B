package org.firstinspires.ftc.teamcode.shot;

/** How the fire gate is asked. */
public enum FireMode {
    /** TeleOp auto-fire: confidence and P(make) over their thresholds for 2 loops, volley hysteresis. */
    AUTO_SCORE(0),
    /** RT held: hard gates plus P(make) over the assist threshold. */
    AIM_ASSIST(1),
    /** RT fires the preset (the hand shot's gates). */
    MANUAL(2),
    /** The preset with rule and safety gates plus NO_RECENT_FIX only. */
    HAND_SHOT(3),
    /** The task's minimum P(make). */
    AUTO(4);

    /** Logged. */
    public final int code;

    FireMode(int code) {
        this.code = code;
    }

    public boolean isPreset() {
        return this == MANUAL || this == HAND_SHOT;
    }
}
