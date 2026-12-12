package org.firstinspires.ftc.teamcode.queenbee.logic.control;

/**
 * Mode changes from button presses (edges, not holds), as in proposal/controls.json:
 * D-pad left = POLLEN, D-pad right = NECTAR (both: in MANUAL they are shot reset and lift instead, so they do not change the mode),
 * left stick press = FLOWER (again: POLLEN), right stick press = MANUAL (again: back to the last mode). Pure Java.
 */
public final class ModeSelector {
    private Mode mode = Mode.POLLEN;
    private Mode beforeManual = Mode.POLLEN;
    private boolean changed;

    public Mode mode() {
        return mode;
    }

    /** True for one call after the mode changed (rumble then). */
    public boolean takeChanged() {
        boolean c = changed;
        changed = false;
        return c;
    }

    /** Feed the press edges of one loop. */
    public void update(boolean pollenPress, boolean nectarPress, boolean flowerPress, boolean manualPress) {
        if (manualPress) {
            if (mode == Mode.MANUAL) {
                set(beforeManual);
            } else {
                beforeManual = mode;
                set(Mode.MANUAL);
            }
            return;
        }
        if (mode == Mode.MANUAL) {
            return;  // D-pad left and right are MANUAL controls; the stick press leaves MANUAL only through RS
        }
        if (flowerPress) {
            set(mode == Mode.FLOWER ? Mode.POLLEN : Mode.FLOWER);
        } else if (pollenPress) {
            set(Mode.POLLEN);
        } else if (nectarPress) {
            set(Mode.NECTAR);
        }
    }

    private void set(Mode m) {
        if (m != mode) {
            mode = m;
            changed = true;
        }
    }
}
