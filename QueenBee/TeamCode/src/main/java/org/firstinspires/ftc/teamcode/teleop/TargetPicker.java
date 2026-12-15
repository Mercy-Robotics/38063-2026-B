package org.firstinspires.ftc.teamcode.teleop;

import org.firstinspires.ftc.teamcode.config.TuningView;

/**
 * The gamepad 2 target picker (PORT-MAP.md 6.2.6, on by the user's decision 2026-12-12): LB steps to the previous
 * target, RB to the next (both wrap; the first press from nothing picks the first or the last). The list is the three
 * score spots of {@link ShotSpots}, our two FLOWERs, and the three park spots of {@code game/ParkSpots}. RT, LT, or
 * D-pad down then runs that button's job for the picked target when the kinds match, and its normal job otherwise; the
 * forced park uses a picked park spot if it is free. The pick clears when the action it started ends, or after
 * {@code Assist.PICK_CLEAR_S} (10 s) unused. MANUAL ignores the pick (presses and the pick itself). Pure,
 * allocation-free.
 */
public final class TargetPicker {
    /** The default clear time (s) when the view lacks {@code Assist.PICK_CLEAR_S} [TUNE]. */
    public static final double CLEAR_S = 10.0;

    /** What a target is for. */
    public enum Kind { SCORE, FLOWER, PARK }

    /** The list, in step order. Code order is the log order: append only. */
    public enum Target {
        SCORE_SPOT_1(Kind.SCORE, 0, "score spot 1"),
        SCORE_SPOT_2(Kind.SCORE, 1, "score spot 2"),
        SCORE_SPOT_3(Kind.SCORE, 2, "score spot 3"),
        FLOWER_WALL(Kind.FLOWER, 0, "FLOWER wall"),
        FLOWER_REAR(Kind.FLOWER, 1, "FLOWER rear"),
        PARK_LOW(Kind.PARK, 0, "park Plow"),
        PARK_MID(Kind.PARK, 1, "park Pmid"),
        PARK_HIGH(Kind.PARK, 2, "park Phigh");

        public final Kind kind;
        /** The index inside its kind: the {@link ShotSpots} spot, the FLOWER (0 wall, 1 rear), or the park spot. */
        public final int index;
        /** The Driver Station text after "PICK: ". */
        public final String label;

        Target(Kind kind, int index, String label) {
            this.kind = kind;
            this.index = index;
            this.label = label;
        }

        private static final Target[] VALUES = values();

        /** The target of a logged ordinal ({@code Requests.targetPick}), or null. */
        public static Target of(int ordinal) {
            return ordinal >= 0 && ordinal < VALUES.length ? VALUES[ordinal] : null;
        }
    }

    private static final Target[] ALL = Target.values();

    private final TuningView view;
    private final int slotClear;

    /** A picker over the step-3 view (null: the default clear time). */
    public TargetPicker(TuningView view) {
        this.view = view;
        slotClear = view == null ? -1 : view.slotOf("Assist.PICK_CLEAR_S", 0);
    }

    public TargetPicker() {
        this(null);
    }

    /** The clear time now (s). */
    public double clearS() {
        return slotClear >= 0 ? view.getDouble(slotClear) : CLEAR_S;
    }

    private Target pick;
    private double lastUseS;
    private boolean inUse;
    private boolean changed;

    /** Gamepad 2 LB press. */
    public void previous(double nowS) {
        int i = pick == null ? ALL.length - 1 : (pick.ordinal() + ALL.length - 1) % ALL.length;
        set(ALL[i], nowS);
    }

    /** Gamepad 2 RB press. */
    public void next(double nowS) {
        int i = pick == null ? 0 : (pick.ordinal() + 1) % ALL.length;
        set(ALL[i], nowS);
    }

    private void set(Target t, double nowS) {
        pick = t;
        lastUseS = nowS;
        inUse = false;
        changed = true;
    }

    /**
     * One loop: {@code actionKind} is the kind of the assist running for a held button this loop (null: none). While
     * that matches the pick, the pick is in use; when such an action ends, the pick clears. Unused for
     * {@link #clearS()}, it clears.
     */
    public void update(Kind actionKind, double nowS) {
        if (pick == null) {
            return;
        }
        if (actionKind == pick.kind) {
            inUse = true;
            lastUseS = nowS;
            return;
        }
        if (inUse) {
            clear();
            return;
        }
        if (nowS - lastUseS >= clearS()) {
            clear();
        }
    }

    /** Clears the pick. */
    public void clear() {
        if (pick != null) {
            changed = true;
        }
        pick = null;
        inUse = false;
    }

    /** The pick (null: none). */
    public Target pick() {
        return pick;
    }

    /** The pick if it matches {@code kind}, else null (the button runs its normal job). */
    public Target pickFor(Kind kind) {
        return pick != null && pick.kind == kind ? pick : null;
    }

    /** The pick as {@code Requests.targetPick} (its ordinal, or -1). */
    public int pickIndex() {
        return pick == null ? -1 : pick.ordinal();
    }

    /** True once after the pick changed (gamepad 2 blip). */
    public boolean takeChanged() {
        boolean c = changed;
        changed = false;
        return c;
    }

    /** A new OpMode: nothing picked. */
    public void reset() {
        pick = null;
        inUse = false;
        changed = false;
        lastUseS = 0.0;
    }
}
