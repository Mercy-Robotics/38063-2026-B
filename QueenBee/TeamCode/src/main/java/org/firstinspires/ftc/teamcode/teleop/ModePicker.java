package org.firstinspires.ftc.teamcode.teleop;

/** The TeleOp mode: picked in INIT, then a 1 s right stick press switches to MANUAL and back. */
public final class ModePicker {
    private final TeleOpMode only;
    private TeleOpMode mode;
    private TeleOpMode initMode;
    private boolean changed;

    /** @param only the one mode of this OpMode, or null for the driver's pick */
    public ModePicker(TeleOpMode only) {
        this.only = only;
        reset();
    }

    /** A new OpMode. */
    public void reset() {
        mode = only != null ? only : TeleOpMode.AUTO_SCORE;
        initMode = mode;
        changed = false;
    }

    public void pickInInit(TeleOpMode m) {
        if (only != null || m == null) {
            return;
        }
        initMode = m;
        set(m);
    }

    public void toManual() {
        if (only == null) {
            set(TeleOpMode.MANUAL);
        }
    }

    /** Back to the INIT mode, or to AUTO_SCORE when that was MANUAL. */
    public void back() {
        if (only == null && mode == TeleOpMode.MANUAL) {
            set(initMode == TeleOpMode.MANUAL ? TeleOpMode.AUTO_SCORE : initMode);
        }
    }

    private void set(TeleOpMode m) {
        if (m != mode) {
            mode = m;
            changed = true;
        }
    }

    public TeleOpMode mode() {
        return mode;
    }

    /** True once after the mode changed. */
    public boolean takeChanged() {
        boolean c = changed;
        changed = false;
        return c;
    }
}
