package org.firstinspires.ftc.teamcode.teleop;

import org.firstinspires.ftc.teamcode.io.GamepadOutputs;

/**
 * The rumble table (PORT-MAP.md 6.7; StarterBot values kept, research takeaway D8 added): each {@link Cue} is a short
 * pattern of pulses, queued per gamepad and sent one pulse at a time as {@link GamepadOutputs#rumbleMs} (the IO starts a
 * rumble of that length when the value is above 0). A cue on a pad replaces the pulses still waiting there, except that
 * a cue never cuts a fault or a forced-park pulse that is still queued (the ones that matter most). Pure, allocation-free
 * after construction; the loop time is passed in.
 */
public final class Feedback {
    /** One blip (ms) [TUNE]. */
    public static final int BLIP_MS = 60;
    /** One short rumble (ms): the StarterBot's "arrived". */
    public static final int SHORT_MS = 100;
    /** One long rumble (ms) [TUNE]. */
    public static final int LONG_MS = 400;
    /** The fault rumble (ms, StarterBot). */
    public static final int FAULT_MS = 500;
    /** The forced-park takeover rumble (ms, PORT-MAP.md 6.7). */
    public static final int TAKEOVER_MS = 300;
    /** Gap between the pulses of one cue (ms) [TUNE]. */
    public static final int GAP_MS = 120;
    /** "Requested but not arrived" fires after this long (s, PORT-MAP.md 6.7) [TUNE]. */
    public static final double NOT_ARRIVED_S = 0.7;

    /** Gamepad masks. */
    public static final int PAD1 = 1;
    public static final int PAD2 = 2;
    public static final int BOTH = PAD1 | PAD2;

    /** The rumble table. Code order is the log order: append only. */
    public enum Cue {
        /** An assist started (60 ms). */
        STARTED(false, BLIP_MS),
        /** An assist arrived (100 ms). */
        ARRIVED(false, SHORT_MS),
        /** An action finished: 2 blips. */
        DONE(false, BLIP_MS, BLIP_MS),
        /** A fault was raised (500 ms). */
        FAULT(true, FAULT_MS),
        /** Requested but not arrived in 0.7 s (score, dock, park): 3 short. */
        NOT_ARRIVED(false, SHORT_MS, SHORT_MS, SHORT_MS),
        /** Holding COLLECT while full (G407): 1 long, repeated every 1 s by the caller. */
        FULL(false, LONG_MS),
        /** One countdown second (G410 unlock at 60 s, and the match end): 1 blip per second, 5 in all. */
        COUNTDOWN(false, BLIP_MS),
        /** PARK NOW: the forced park takes over in 3 s: 2 short. */
        PARK_NOW(true, SHORT_MS, SHORT_MS),
        /** The forced park took over (300 ms). */
        TAKEOVER(true, TAKEOVER_MS),
        /** The forced park cancelled (U2a): 1 long on both pads. */
        PARK_CANCELLED(true, LONG_MS),
        /** An early request was dropped: 1 short. */
        DROPPED(false, SHORT_MS),
        /** Mode AUTO_SCORE: 1 blip. */
        MODE_AUTO_SCORE(false, BLIP_MS),
        /** Mode AIM_ASSIST: 2 blips. */
        MODE_AIM_ASSIST(false, BLIP_MS, BLIP_MS),
        /** Mode MANUAL: 1 long. */
        MODE_MANUAL(false, LONG_MS),
        /** Field-centric on: 1 buzz (StarterBot). */
        FIELD_CENTRIC(false, SHORT_MS),
        /** Robot-centric on: 2 blips (StarterBot). */
        ROBOT_CENTRIC(false, BLIP_MS, BLIP_MS),
        /** The gamepad 2 pick changed: 1 blip. */
        PICK(false, BLIP_MS),
        /** A goal or an assist was refused (the Driver Station names it): 1 long. */
        REFUSED(false, LONG_MS),
        /** A ball fired: 1 blip. */
        FIRED(false, BLIP_MS),
        /** The forced park is parked and at rest: 2 blips. */
        PARKED(true, BLIP_MS, BLIP_MS),
        /** Mode AUTONOMOUS (AUTONOMY.md 9): 3 blips. */
        MODE_AUTONOMOUS(false, BLIP_MS, BLIP_MS, BLIP_MS);

        /** A pulse later cues never cut. */
        public final boolean sticky;
        final int[] pulses;

        Cue(boolean sticky, int... pulses) {
            this.sticky = sticky;
            this.pulses = pulses;
        }

        /** The pulse lengths (ms), in order. */
        public int pulseCount() {
            return pulses.length;
        }

        public int pulse(int i) {
            return pulses[i];
        }
    }

    /** The cue for a mode change (PORT-MAP.md 6.3). */
    public static Cue modeCue(TeleOpMode m) {
        switch (m) {
            case AIM_ASSIST:
                return Cue.MODE_AIM_ASSIST;
            case MANUAL:
                return Cue.MODE_MANUAL;
            case AUTONOMOUS:
                return Cue.MODE_AUTONOMOUS;
            default:
                return Cue.MODE_AUTO_SCORE;
        }
    }

    private static final int SLOTS = 8;

    /** Per pad: pulse lengths and start times waiting, in order. */
    private final int[][] ms = new int[2][SLOTS];
    private final double[][] at = new double[2][SLOTS];
    private final boolean[][] sticky = new boolean[2][SLOTS];
    private final int[] count = new int[2];
    private final Cue[] last = new Cue[2];
    private final double[] lastAt = {Double.NEGATIVE_INFINITY, Double.NEGATIVE_INFINITY};

    /** Queues {@code cue} on the pads of {@code padMask} from {@code tS}. */
    public void cue(Cue c, int padMask, double tS) {
        if (c == null) {
            return;
        }
        for (int p = 0; p < 2; p++) {
            if ((padMask & (1 << p)) == 0) {
                continue;
            }
            // keep the sticky pulses still waiting, drop the rest
            int keep = 0;
            double t = tS;
            for (int i = 0; i < count[p]; i++) {
                if (sticky[p][i]) {
                    ms[p][keep] = ms[p][i];
                    at[p][keep] = at[p][i];
                    sticky[p][keep] = true;
                    t = Math.max(t, at[p][keep] + (ms[p][keep] + GAP_MS) / 1000.0);
                    keep++;
                }
            }
            count[p] = keep;
            for (int i = 0; i < c.pulses.length && count[p] < SLOTS; i++) {
                ms[p][count[p]] = c.pulses[i];
                at[p][count[p]] = t;
                sticky[p][count[p]] = c.sticky;
                count[p]++;
                t += (c.pulses[i] + GAP_MS) / 1000.0;
            }
            last[p] = c;
            lastAt[p] = tS;
        }
    }

    /** One loop: the pulses due by {@code tS} are written (one per pad per loop); otherwise 0. */
    public void update(double tS, GamepadOutputs out) {
        for (int p = 0; p < 2; p++) {
            out.rumbleMs[p] = 0;
            if (count[p] > 0 && at[p][0] <= tS + 1e-9) {
                out.rumbleMs[p] = ms[p][0];
                for (int i = 1; i < count[p]; i++) {
                    ms[p][i - 1] = ms[p][i];
                    at[p][i - 1] = at[p][i];
                    sticky[p][i - 1] = sticky[p][i];
                }
                count[p]--;
            }
        }
    }

    /** Pulses still waiting on pad {@code pad} (0 or 1). */
    public int pending(int pad) {
        return count[pad];
    }

    /** The last cue queued on pad {@code pad}, or null. */
    public Cue lastCue(int pad) {
        return last[pad];
    }

    /** When the last cue on pad {@code pad} was queued (s). */
    public double lastCueAt(int pad) {
        return lastAt[pad];
    }

    /** A new OpMode: nothing waiting. */
    public void reset() {
        count[0] = 0;
        count[1] = 0;
        last[0] = null;
        last[1] = null;
        lastAt[0] = Double.NEGATIVE_INFINITY;
        lastAt[1] = Double.NEGATIVE_INFINITY;
    }
}
