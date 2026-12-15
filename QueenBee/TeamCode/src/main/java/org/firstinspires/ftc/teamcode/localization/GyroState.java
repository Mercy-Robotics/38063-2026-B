package org.firstinspires.ftc.teamcode.localization;

/**
 * Where the Pinpoint gyro zero stands (LOCALIZATION.md 6.6.1, {@code GyroGuard}; AUTO-SPIN.md C1). One of these is always
 * on the INIT screen (G12). AUTO arms only on {@link #allowsAuto()}.
 */
public enum GyroState {
    /** No still second yet since the INIT confirm (or the robot is moving): no zero taken. "Gyro: waiting for still". */
    WAITING_STILL("waiting for still"),
    /** A zero runs (status CALIBRATING, about 0.25 s); START waits for it. "Gyro: zeroing". */
    ZEROING("zeroing"),
    /** A zero taken while still, and its drift check passed (pods and hub IMU). "Gyro: OK". */
    OK("OK"),
    /** The last zero failed its drift check; a re-zero follows once still. "Gyro: DRIFTING". */
    DRIFTING("DRIFTING"),
    /** {@code GYRO_MAX_ZEROS} zeros in a row all drifted: AUTO does not arm until a new INIT confirm. */
    REFUSED("REFUSED"),
    /**
     * No healthy hub IMU: the zero was taken and drift-checked on the pods alone. Arms AUTO like {@link #OK}; the INIT
     * line says so ("Gyro: no IMU, pods only").
     */
    NO_IMU_PODS_ONLY("no IMU, pods only");

    /** The short INIT text after "Gyro: " (GyroGuard's status line adds the numbers). */
    public final String label;

    GyroState(String label) {
        this.label = label;
    }

    /** True when AUTO may arm on this state (LOCALIZATION.md 6.1 "AUTO arms only when"; HeadingGate GATE_GYRO). */
    public boolean allowsAuto() {
        return this == OK || this == NO_IMU_PODS_ONLY;
    }
}
