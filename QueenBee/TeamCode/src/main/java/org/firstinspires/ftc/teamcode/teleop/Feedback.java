package org.firstinspires.ftc.teamcode.teleop;

import org.firstinspires.ftc.teamcode.io.GamepadOutputs;

/**
 * The rumble table. Each {@link Cue} is a short pulse pattern queued per gamepad and sent one pulse at a time. A new
 * cue replaces the pulses still waiting on its pad, except sticky ones (faults and the forced park).
 */
public final class Feedback {
    public static final int BLIP_MS = 60;
    public static final int SHORT_MS = 100;
    public static final int LONG_MS = 400;
    public static final int FAULT_MS = 500;
    public static final int TAKEOVER_MS = 300;
    /** Between the pulses of one cue. */
    public static final int GAP_MS = 120;
    /** "Requested but not arrived" fires after this long. */
    public static final double NOT_ARRIVED_S = 0.7;

    public static final int PAD1 = 1;
    public static final int PAD2 = 2;
    public static final int BOTH = PAD1 | PAD2;

    /** Code order is the log order: append only. */
    public enum Cue {
        STARTED(false, BLIP_MS),
        ARRIVED(false, SHORT_MS),
        DONE(false, BLIP_MS, BLIP_MS),
        FAULT(true, FAULT_MS),
        NOT_ARRIVED(false, SHORT_MS, SHORT_MS, SHORT_MS),
        /** The caller repeats it every second while COLLECT is held at 4 balls (G407). */
        FULL(false, LONG_MS),
        COUNTDOWN(false, BLIP_MS),
        /** The forced park takes over in 3 s. */
        PARK_NOW(true, SHORT_MS, SHORT_MS),
        TAKEOVER(true, TAKEOVER_MS),
        PARK_CANCELLED(true, LONG_MS),
        DROPPED(false, SHORT_MS),
        MODE_AUTO_SCORE(false, BLIP_MS),
        MODE_AIM_ASSIST(false, BLIP_MS, BLIP_MS),
        MODE_MANUAL(false, LONG_MS),
        FIELD_CENTRIC(false, SHORT_MS),
        ROBOT_CENTRIC(false, BLIP_MS, BLIP_MS),
        PICK(false, BLIP_MS),
        REFUSED(false, LONG_MS),
        FIRED(false, BLIP_MS),
        PARKED(true, BLIP_MS, BLIP_MS),
        MODE_AUTONOMOUS(false, BLIP_MS, BLIP_MS, BLIP_MS);

        /** Later cues never cut its pulses. */
        public final boolean sticky;
        final int[] pulses;

        Cue(boolean sticky, int... pulses) {
            this.sticky = sticky;
            this.pulses = pulses;
        }

        public int pulseCount() {
            return pulses.length;
        }

        public int pulse(int i) {
            return pulses[i];
        }
    }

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

    /** Per pad, in order: waiting pulse lengths and start times. */
    private final int[][] ms = new int[2][SLOTS];
    private final double[][] at = new double[2][SLOTS];
    private final boolean[][] sticky = new boolean[2][SLOTS];
    private final int[] count = new int[2];
    private final Cue[] last = new Cue[2];

    public void cue(Cue c, int padMask, double tS) {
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
        }
    }

    /** One loop: writes at most one due pulse per pad, else 0. */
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

    /** Pulses still waiting on a pad (0 or 1). */
    public int pending(int pad) {
        return count[pad];
    }

    public Cue lastCue(int pad) {
        return last[pad];
    }

    /** A new OpMode. */
    public void reset() {
        count[0] = 0;
        count[1] = 0;
        last[0] = null;
        last[1] = null;
    }
}
