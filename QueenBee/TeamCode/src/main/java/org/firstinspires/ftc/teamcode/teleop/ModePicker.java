package org.firstinspires.ftc.teamcode.teleop;

/**
 * The TeleOp mode (PORT-MAP.md 6.2 and 6.3; decisions A3, P3, P2; replaces the skeleton's {@code Mode} and
 * {@code ModeSelector}): picked in INIT by a 1 s hold (Y AUTO_SCORE, X AIM_ASSIST, LB MANUAL), default AUTO_SCORE; after
 * PLAY, right stick press held 1 s switches to MANUAL, and in MANUAL the same hold goes back to the INIT mode (AUTO_SCORE
 * when the INIT mode was MANUAL). The QB Manual TeleOp builds it MANUAL-only. A change is reported once
 * ({@link #takeChanged}) for the rumble: 1 blip AUTO_SCORE, 2 blips AIM_ASSIST, 1 long MANUAL, 3 blips AUTONOMOUS (picked
 * in INIT only when {@code Autonomy.ENABLED}, AUTONOMY.md 9). Pure, allocation-free.
 */
public final class ModePicker {
    private final boolean manualOnly;
    private TeleOpMode mode;
    private TeleOpMode initMode;
    private boolean changed;

    /** {@code manualOnly}: the QB Manual TeleOp (MANUAL always, no switching). */
    public ModePicker(boolean manualOnly) {
        this.manualOnly = manualOnly;
        reset();
    }

    /** A new OpMode: the default mode. */
    public void reset() {
        mode = manualOnly ? TeleOpMode.MANUAL : TeleOpMode.AUTO_SCORE;
        initMode = mode;
        changed = false;
    }

    /** INIT: a mode hold fired. */
    public void pickInInit(TeleOpMode m) {
        if (manualOnly || m == null) {
            return;
        }
        initMode = m;
        set(m);
    }

    /** After PLAY: RS held 1 s outside MANUAL. */
    public void toManual() {
        if (!manualOnly) {
            set(TeleOpMode.MANUAL);
        }
    }

    /** After PLAY: RS held 1 s in MANUAL: back to the INIT mode. */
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

    /** The mode picked in INIT ("back to the INIT mode"). */
    public TeleOpMode initMode() {
        return initMode;
    }

    public boolean manualOnly() {
        return manualOnly;
    }

    /** True once after the mode changed (rumble and the Kinetic labels then). */
    public boolean takeChanged() {
        boolean c = changed;
        changed = false;
        return c;
    }

    /** The mode-change rumble: blips (1 AUTO_SCORE, 2 AIM_ASSIST, 3 AUTONOMOUS), or 0 for MANUAL's one long rumble. */
    public static int blips(TeleOpMode m) {
        switch (m) {
            case AIM_ASSIST:
                return 2;
            case MANUAL:
                return 0;
            case AUTONOMOUS:
                return 3;
            default:
                return 1;
        }
    }
}
