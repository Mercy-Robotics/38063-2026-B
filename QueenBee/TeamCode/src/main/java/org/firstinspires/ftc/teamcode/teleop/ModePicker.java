package org.firstinspires.ftc.teamcode.teleop;

/** The TeleOp mode: picked in INIT, then a 1 s right stick press switches to MANUAL and back. */
public final class ModePicker {
    private final boolean manualOnly;
    private TeleOpMode mode;
    private TeleOpMode initMode;
    private boolean changed;

    /** @param manualOnly the QB Manual TeleOp: always MANUAL */
    public ModePicker(boolean manualOnly) {
        this.manualOnly = manualOnly;
        reset();
    }

    /** A new OpMode. */
    public void reset() {
        mode = manualOnly ? TeleOpMode.MANUAL : TeleOpMode.AUTO_SCORE;
        initMode = mode;
        changed = false;
    }

    public void pickInInit(TeleOpMode m) {
        if (manualOnly || m == null) {
            return;
        }
        initMode = m;
        set(m);
    }

    public void toManual() {
        if (!manualOnly) {
            set(TeleOpMode.MANUAL);
        }
    }

    /** Back to the INIT mode, or to AUTO_SCORE when that was MANUAL. */
    public void back() {
        if (!manualOnly && mode == TeleOpMode.MANUAL) {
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
