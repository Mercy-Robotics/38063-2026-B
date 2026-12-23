package org.firstinspires.ftc.teamcode.auto.plan;

/**
 * What a plan optimizes: the 30 s AUTO (parked by the end), the rolling TeleOp window, or the risk-aware last 30 s of
 * TeleOp, which ends at the forced park. Logged by ordinal: append only.
 */
public enum Horizon {
    AUTO,
    TELEOP,
    ENDGAME
}
