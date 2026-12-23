package org.firstinspires.ftc.teamcode.teleop;

/**
 * The gamepad 2 target picker: LB and RB step through the list, wrapping. A held assist button runs the picked target
 * when the kinds match, and its normal job otherwise. The pick clears when its action ends, or after {@link #CLEAR_S}
 * unused.
 */
public final class TargetPicker {
    public enum Kind { SCORE, FLOWER, PARK }

    /** Step order. Code order is the log order: append only. */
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
        /** Index inside its kind: the {@link ShotSpots} spot, the FLOWER (0 wall, 1 rear), or the park spot. */
        public final int index;
        /** The Driver Station text after "PICK: ". */
        public final String label;

        Target(Kind kind, int index, String label) {
            this.kind = kind;
            this.index = index;
            this.label = label;
        }
    }

    static final double CLEAR_S = 10.0;
    private static final Target[] ALL = Target.values();

    private Target pick;
    private double lastUseS;
    private boolean inUse;
    private boolean changed;

    public void previous(double nowS) {
        int i = pick == null ? ALL.length - 1 : (pick.ordinal() + ALL.length - 1) % ALL.length;
        set(ALL[i], nowS);
    }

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

    /** One loop. {@code actionKind} is the kind of the running assist (null: none). */
    public void update(Kind actionKind, double nowS) {
        if (pick == null) {
            return;
        }
        if (actionKind == pick.kind) {
            inUse = true;
            lastUseS = nowS;
            return;
        }
        if (inUse || nowS - lastUseS >= CLEAR_S) {
            clear();
        }
    }

    public void clear() {
        if (pick != null) {
            changed = true;
        }
        pick = null;
        inUse = false;
    }

    public Target pick() {
        return pick;
    }

    /** The pick if it matches {@code kind}, else null. */
    public Target pickFor(Kind kind) {
        return pick != null && pick.kind == kind ? pick : null;
    }

    /** The pick's ordinal, or -1. */
    public int pickIndex() {
        return pick == null ? -1 : pick.ordinal();
    }

    /** True once after the pick changed. */
    public boolean takeChanged() {
        boolean c = changed;
        changed = false;
        return c;
    }

    /** A new OpMode. */
    public void reset() {
        pick = null;
        inUse = false;
        changed = false;
        lastUseS = 0.0;
    }
}
