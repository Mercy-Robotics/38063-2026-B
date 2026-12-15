package org.firstinspires.ftc.teamcode.subsystems;

import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.core.PortedFrom;
import org.firstinspires.ftc.teamcode.game.Alliance;

/**
 * The driver light (PORT-MAP.md 6.7; goBILDA RGB indicator): the priority table, first match wins, and a change limiter
 * of at most {@link #MAX_CHANGES_PER_S} output changes in any 1 s window (under the R202 5 Hz line). Merged with the
 * StarterBot {@code LightPattern} (the "fast" flash is the limiter's top rate: 4 changes per second, so a 2 Hz blink;
 * "slow" is 1 Hz).
 * <p>
 * The colors are indicator positions from the goBILDA chart: white, green, orange, and violet (purple) are the step-3
 * view of {@code QbTuning.Led}; red, yellow, sage, azure, and blue are {@link #RED} and the others below until
 * {@code QbTuning.Led} gains them (docs/m5/handoffs-teleop.md) [VERIFY on the indicator's chart].
 * <p>
 * Pure Java, allocation-free after construction. {@link #update} runs once per loop.
 */
@PortedFrom("skeleton:logic/control/LedPattern.java")
public final class LedPattern {
    /** At most this many output changes in any 1 s window (PORT-MAP.md 6.7). */
    public static final int MAX_CHANGES_PER_S = 4;
    /** Fast flash: one change every 0.25 s (the limiter's top rate). */
    public static final double FAST_HALF_PERIOD_S = 0.25;
    /** Slow flash: 1 Hz. */
    public static final double SLOW_HALF_PERIOD_S = 0.5;
    /** The endgame cue lasts this long after 1:00 left (PORT-MAP.md 6.7 row 3). */
    public static final double ENDGAME_CUE_S = 2.0;

    // goBILDA RGB indicator chart positions for colors QbTuning.Led does not hold yet [VERIFY on the chart]
    public static final double RED = 0.279; // VERIFY
    public static final double YELLOW = 0.388; // VERIFY
    public static final double SAGE = 0.444; // VERIFY
    public static final double AZURE = 0.555; // VERIFY
    public static final double BLUE = 0.611; // VERIFY

    /** How a light shows. */
    public enum Flash { SOLID, SLOW, FAST, ALTERNATE }

    /** The PORT-MAP.md 6.7 rows, in priority order (first match wins). Code order is the log order: append only. */
    public enum Light {
        /** 1: red fast: loop error, sticks only, or FATAL. */
        LOOP_ERROR(Flash.FAST),
        /** 2: red and orange alternating 1 Hz: Expansion Hub lost. */
        EH_LOST(Flash.ALTERNATE),
        /** 3: white fast for 2 s: endgame start (1:00 left), the forced park armed. */
        ENDGAME_CUE(Flash.FAST),
        /** 4: azure fast: PARK NOW (3 s or less to the takeover), or the forced park unavailable. */
        PARK_NOW(Flash.FAST),
        /** 5: white slow: the first 5 s after 100 s (last 20 s): go park. */
        GO_PARK(Flash.SLOW),
        /** 6: orange slow: turret zero INVALID or re-homing (no turret shots). */
        TURRET_ZERO(Flash.SLOW),
        /** 7: green fast: firing (FEED_ONE). */
        FIRING(Flash.FAST),
        /** 8: green solid: shot ready. */
        SHOT_READY(Flash.SOLID),
        /** 9: yellow slow: score asked but refused. */
        SCORE_REFUSED(Flash.SLOW),
        /** 10: violet: FLOWER assist or pull. */
        FLOWER(Flash.SOLID),
        /** 11: sage: collecting. */
        COLLECTING(Flash.SOLID),
        /** 12a: azure solid: parked. */
        PARKED(Flash.SOLID),
        /** 12b: azure slow: driving to park (the assist or the forced park). */
        PARK_DRIVING(Flash.SLOW),
        /** 13: white slow: end game after the alert. */
        ENDGAME_LATE(Flash.SLOW),
        /** 14: orange solid: field position unknown (assists refuse). */
        POSITION_UNKNOWN(Flash.SOLID),
        /** 15: the alliance color: ready. */
        READY(Flash.SOLID);

        public final Flash flash;

        Light(Flash flash) {
            this.flash = flash;
        }
    }

    /** This loop's conditions, filled in place by {@code teleop/Feedback} (or a test). */
    public static final class In {
        public boolean loopError;
        public boolean ehLost;
        /** Inside the 2 s after 1:00 left. */
        public boolean endgameCue;
        /** The forced park's CUE state, or UNAVAILABLE. */
        public boolean parkNow;
        /** The first 5 s after 100 s of TeleOp (the last 20 s). */
        public boolean goPark;
        public boolean turretZeroInvalid;
        public boolean firing;
        public boolean shotReady;
        public boolean scoreRefused;
        public boolean flower;
        public boolean collecting;
        public boolean parked;
        public boolean parkDriving;
        /** In the end game (1:00 left or less) after its alert. */
        public boolean endgameLate;
        public boolean positionUnknown;
        public Alliance alliance = Alliance.RED;

        public void clear() {
            loopError = false;
            ehLost = false;
            endgameCue = false;
            parkNow = false;
            goPark = false;
            turretZeroInvalid = false;
            firing = false;
            shotReady = false;
            scoreRefused = false;
            flower = false;
            collecting = false;
            parked = false;
            parkDriving = false;
            endgameLate = false;
            positionUnknown = false;
        }
    }

    private final TuningView view;
    private final int slotOff;
    private final int slotWhite;
    private final int slotGreen;
    private final int slotOrange;
    private final int slotViolet;

    /** The times of the last {@link #MAX_CHANGES_PER_S} output changes (a ring). */
    private final double[] changeT = new double[MAX_CHANGES_PER_S];
    private int changeHead;
    private double out = Double.NaN;
    private Light light = Light.READY;
    private Light shownLight = Light.READY;

    /** A light over the step-3 tuning view (null: the chart defaults). */
    public LedPattern(TuningView view) {
        this.view = view;
        slotOff = slot(view, "Led.OFF");
        slotWhite = slot(view, "Led.WHITE");
        slotGreen = slot(view, "Led.GREEN");
        slotOrange = slot(view, "Led.ORANGE");
        slotViolet = slot(view, "Led.PURPLE");
        for (int i = 0; i < changeT.length; i++) {
            changeT[i] = Double.NEGATIVE_INFINITY;
        }
    }

    private static int slot(TuningView v, String name) {
        return v == null ? -1 : v.slotOf(name, 0);
    }

    private double tuned(int slot, double fallback) {
        return slot >= 0 ? view.getDouble(slot) : fallback;
    }

    /** The first matching row of the table. */
    public static Light pick(In in) {
        if (in.loopError) {
            return Light.LOOP_ERROR;
        }
        if (in.ehLost) {
            return Light.EH_LOST;
        }
        if (in.endgameCue) {
            return Light.ENDGAME_CUE;
        }
        if (in.parkNow) {
            return Light.PARK_NOW;
        }
        if (in.goPark) {
            return Light.GO_PARK;
        }
        if (in.turretZeroInvalid) {
            return Light.TURRET_ZERO;
        }
        if (in.firing) {
            return Light.FIRING;
        }
        if (in.shotReady) {
            return Light.SHOT_READY;
        }
        if (in.scoreRefused) {
            return Light.SCORE_REFUSED;
        }
        if (in.flower) {
            return Light.FLOWER;
        }
        if (in.collecting) {
            return Light.COLLECTING;
        }
        if (in.parked) {
            return Light.PARKED;
        }
        if (in.parkDriving) {
            return Light.PARK_DRIVING;
        }
        if (in.endgameLate) {
            return Light.ENDGAME_LATE;
        }
        if (in.positionUnknown) {
            return Light.POSITION_UNKNOWN;
        }
        return Light.READY;
    }

    /** The "on" color of a light (indicator position). */
    public double color(Light l, Alliance alliance) {
        switch (l) {
            case LOOP_ERROR:
            case EH_LOST:
                return RED;
            case ENDGAME_CUE:
            case GO_PARK:
            case ENDGAME_LATE:
                return tuned(slotWhite, 1.0);
            case PARK_NOW:
            case PARKED:
            case PARK_DRIVING:
                return AZURE;
            case TURRET_ZERO:
            case POSITION_UNKNOWN:
                return tuned(slotOrange, 0.333);
            case FIRING:
            case SHOT_READY:
                return tuned(slotGreen, 0.5);
            case SCORE_REFUSED:
                return YELLOW;
            case FLOWER:
                return tuned(slotViolet, 0.722);
            case COLLECTING:
                return SAGE;
            default:
                return alliance == Alliance.BLUE ? BLUE : RED;
        }
    }

    /** The "off" phase of a flash: off, or orange for the EH-lost alternation. */
    private double offColor(Light l) {
        return l == Light.EH_LOST ? tuned(slotOrange, 0.333) : tuned(slotOff, 0.0);
    }

    /** The wanted position this instant, before the limiter. */
    public double wanted(Light l, Alliance alliance, double tS) {
        double on = color(l, alliance);
        double half;
        switch (l.flash) {
            case FAST:
                half = FAST_HALF_PERIOD_S;
                break;
            case SLOW:
            case ALTERNATE:
                half = SLOW_HALF_PERIOD_S;
                break;
            default:
                return on;
        }
        long k = (long) Math.floor(tS / half);
        return (k & 1L) == 0L ? on : offColor(l);
    }

    /**
     * One loop: the light for {@code in} at {@code tS} (s, monotonic), held while a change would make more than
     * {@link #MAX_CHANGES_PER_S} changes in the last second. Returns the indicator position to send.
     */
    public double update(In in, double tS) {
        light = pick(in);
        double want = wanted(light, in.alliance, tS);
        if (Double.isNaN(out)) {
            out = want;
            shownLight = light;
            return out;
        }
        if (want != out) {
            double oldest = changeT[changeHead];
            if (tS - oldest >= 1.0) {
                changeT[changeHead] = tS;
                changeHead = (changeHead + 1) % changeT.length;
                out = want;
                shownLight = light;
            }
        } else {
            shownLight = light;
        }
        return out;
    }

    /** The light the table picked on the last {@link #update}. */
    public Light light() {
        return light;
    }

    /** The light whose color is shown (it lags {@link #light()} only while the limiter holds a change). */
    public Light shownLight() {
        return shownLight;
    }

    /** The position sent on the last {@link #update}. */
    public double output() {
        return out;
    }
}
