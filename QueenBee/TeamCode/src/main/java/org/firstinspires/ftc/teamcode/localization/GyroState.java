package org.firstinspires.ftc.teamcode.localization;

/** Where the Pinpoint gyro zero stands (always on the INIT screen). */
public enum GyroState {
    /** No still second yet since the INIT confirm: no zero taken. */
    WAITING_STILL("waiting for still"),
    /** A zero runs; START waits for it. */
    ZEROING("zeroing"),
    /** A zero taken while still, and its drift check passed. */
    OK("OK"),
    /** The last zero failed its drift check; a re-zero follows once still. */
    DRIFTING("DRIFTING"),
    /** Too many zeros in a row drifted: AUTO does not arm until a new INIT confirm. */
    REFUSED("REFUSED"),
    /** Like {@link #OK}, but checked on the pods alone: no healthy hub IMU. */
    NO_IMU_PODS_ONLY("no IMU, pods only");

    /** The words on the INIT screen. */
    public final String label;

    GyroState(String label) {
        this.label = label;
    }

    public boolean allowsAuto() {
        return this == OK || this == NO_IMU_PODS_ONLY;
    }
}
