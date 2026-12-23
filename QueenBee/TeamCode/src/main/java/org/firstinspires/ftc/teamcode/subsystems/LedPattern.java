package org.firstinspires.ftc.teamcode.subsystems;

import org.firstinspires.ftc.teamcode.game.Alliance;

/**
 * The driver light: the first matching row of {@link Light} wins, and the output changes at most
 * {@link #MAX_CHANGES_PER_S} times in any 1 s (R202: flash under 5 Hz). Colors are goBILDA RGB indicator positions.
 * VERIFY on the chart
 */
public final class LedPattern {
    private static final double OFF = 0.0;
    private static final double WHITE = 1.0;
    private static final double GREEN = 0.5;
    private static final double ORANGE = 0.333;
    private static final double PURPLE = 0.722;

    public static final int MAX_CHANGES_PER_S = 4;
    public static final double FAST_HALF_PERIOD_S = 0.25;
    public static final double SLOW_HALF_PERIOD_S = 0.5;
    /** After 1:00 left (s). */
    public static final double ENDGAME_CUE_S = 2.0;

    public static final double RED = 0.279;
    public static final double YELLOW = 0.388;
    public static final double SAGE = 0.444;
    public static final double AZURE = 0.555;
    public static final double BLUE = 0.611;

    public enum Flash { SOLID, SLOW, FAST, ALTERNATE }

    /** In priority order. The ordinal is logged: append only. */
    public enum Light {
        /** Red: a loop error, sticks only, or a FATAL. */
        LOOP_ERROR(Flash.FAST),
        /** Red and orange: the Expansion Hub is lost. */
        EH_LOST(Flash.ALTERNATE),
        /** White: 1:00 left, the forced park is armed. */
        ENDGAME_CUE(Flash.FAST),
        /** Azure: the forced park takes over within 3 s, or is unavailable. */
        PARK_NOW(Flash.FAST),
        /** White: the first 5 s of the last 20 s. */
        GO_PARK(Flash.SLOW),
        /** Orange: no turret shots until re-homed. */
        TURRET_ZERO(Flash.SLOW),
        /** Green. */
        FIRING(Flash.FAST),
        /** Green. */
        SHOT_READY(Flash.SOLID),
        /** Yellow. */
        SCORE_REFUSED(Flash.SLOW),
        /** Violet: a FLOWER assist or pull. */
        FLOWER(Flash.SOLID),
        /** Sage. */
        COLLECTING(Flash.SOLID),
        /** Azure. */
        PARKED(Flash.SOLID),
        /** Azure: the assist or the forced park drives. */
        PARK_DRIVING(Flash.SLOW),
        /** White. */
        ENDGAME_LATE(Flash.SLOW),
        /** Orange: the assists refuse. */
        POSITION_UNKNOWN(Flash.SOLID),
        /** The alliance color. */
        READY(Flash.SOLID);

        public final Flash flash;

        Light(Flash flash) {
            this.flash = flash;
        }
    }

    public static final class In {
        public boolean loopError;
        public boolean ehLost;
        /** Inside the 2 s after 1:00 left. */
        public boolean endgameCue;
        /** The forced park's CUE state, or UNAVAILABLE. */
        public boolean parkNow;
        /** The first 5 s of the last 20 s. */
        public boolean goPark;
        public boolean turretZeroInvalid;
        public boolean firing;
        public boolean shotReady;
        public boolean scoreRefused;
        public boolean flower;
        public boolean collecting;
        public boolean parked;
        public boolean parkDriving;
        /** 1:00 left or less, after the cue. */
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

    private final double[] changeT = new double[MAX_CHANGES_PER_S];
    private int changeHead;
    private double out = Double.NaN;
    private Light light = Light.READY;
    private Light shownLight = Light.READY;

    public LedPattern() {
        for (int i = 0; i < changeT.length; i++) {
            changeT[i] = Double.NEGATIVE_INFINITY;
        }
    }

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

    /** The indicator position while the flash is on. */
    public double color(Light l, Alliance alliance) {
        switch (l) {
            case LOOP_ERROR:
            case EH_LOST:
                return RED;
            case ENDGAME_CUE:
            case GO_PARK:
            case ENDGAME_LATE:
                return WHITE;
            case PARK_NOW:
            case PARKED:
            case PARK_DRIVING:
                return AZURE;
            case TURRET_ZERO:
            case POSITION_UNKNOWN:
                return ORANGE;
            case FIRING:
            case SHOT_READY:
                return GREEN;
            case SCORE_REFUSED:
                return YELLOW;
            case FLOWER:
                return PURPLE;
            case COLLECTING:
                return SAGE;
            default:
                return alliance == Alliance.BLUE ? BLUE : RED;
        }
    }

    private double offColor(Light l) {
        return l == Light.EH_LOST ? ORANGE : OFF;
    }

    /** Before the limiter. */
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

    /** One loop. A change that would break the limit waits. */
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

    public Light light() {
        return light;
    }

    /** Lags {@link #light()} only while the limiter holds a change. */
    public Light shownLight() {
        return shownLight;
    }

    public double output() {
        return out;
    }
}
