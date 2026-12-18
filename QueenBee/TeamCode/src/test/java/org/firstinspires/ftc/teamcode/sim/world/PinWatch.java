package org.firstinspires.ftc.teamcode.sim.world;

/**
 * One robot pair's PIN clock (manual G421; AUTONOMY.md 8 and 11.3): a PIN starts when the pinner holds the other robot
 * against the field (a wall, the HIVE, a FLOWER, or a third robot); it lasts until a release holds for 3 s, where a
 * release is the robots 2 ft apart, either robot 2 ft from where the PIN started, or the pinner itself pinned. Time is
 * counted only while no release holds. Past 3 s it is a MAJOR, and another every 3 s. Truth only; no allocation.
 */
public final class PinWatch {
    /** The PIN limit (s, G421). */
    public static final double LIMIT_S = 3.0;
    /** The release distance (2 ft, G421). */
    public static final double RELEASE_M = 24.0 * 0.0254;
    /** A release must hold this long to end the PIN (s, G421). */
    public static final double RELEASE_HOLD_S = 3.0;
    /** Another MAJOR every this long past the limit (s, G421). */
    public static final double MAJOR_EVERY_S = 3.0;

    private boolean active;
    private double pinS;
    private double releasedS;
    private double pinnerX0;
    private double pinnerY0;
    private double pinnedX0;
    private double pinnedY0;
    private int majorsBefore;
    /** PIN episodes started. */
    public int episodes;
    /** The longest PIN so far (s). */
    public double maxPinS;

    /**
     * One step of {@code h} s: {@code pinning} is the contact condition now (pinner touching the other, the other held
     * against the field), {@code gapM} the gap between the two robots (m, 0 when touching), the two centers, and
     * whether the pinner is itself pinned.
     */
    public void step(double h, boolean pinning, double gapM, double pinnerX, double pinnerY, double pinnedX,
                     double pinnedY, boolean pinnerPinned) {
        if (!active) {
            if (!pinning) {
                return;
            }
            active = true;
            episodes++;
            pinS = 0.0;
            releasedS = 0.0;
            pinnerX0 = pinnerX;
            pinnerY0 = pinnerY;
            pinnedX0 = pinnedX;
            pinnedY0 = pinnedY;
        }
        boolean release = gapM >= RELEASE_M || pinnerPinned
                || Math.hypot(pinnerX - pinnerX0, pinnerY - pinnerY0) >= RELEASE_M
                || Math.hypot(pinnedX - pinnedX0, pinnedY - pinnedY0) >= RELEASE_M;
        if (release && !pinning) {
            releasedS += h;
            if (releasedS >= RELEASE_HOLD_S - 1e-9) {
                majorsBefore += majorsNow();
                active = false;
                pinS = 0.0;
            }
            return;
        }
        releasedS = 0.0;
        pinS += h;
        maxPinS = Math.max(maxPinS, pinS);
    }

    /** True while a PIN is being timed. */
    public boolean active() {
        return active;
    }

    /** The current PIN's counted time (s). */
    public double pinS() {
        return pinS;
    }

    /** True while the current PIN is past the limit. */
    public boolean over() {
        return active && pinS > LIMIT_S;
    }

    private int majorsNow() {
        if (pinS <= LIMIT_S) {
            return 0;
        }
        return 1 + (int) StrictMath.floor((pinS - LIMIT_S) / MAJOR_EVERY_S + 1e-9);
    }

    /** MAJOR fouls so far, every PIN included. */
    public int majors() {
        return majorsBefore + (active ? majorsNow() : 0);
    }
}
