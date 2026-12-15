package org.firstinspires.ftc.teamcode.shot;

import java.io.IOException;
import java.io.InputStream;
import java.util.Arrays;

import org.firstinspires.ftc.teamcode.core.Alerts;

/**
 * Loads a committed shot surface (SHOT-PHYSICS.md 8.3) and compares it with the live inputs. {@link #load} reads the
 * file into one {@code float[]} (no boxing), checks the magic, versions, sizes, hash, and CRC through
 * {@link ShotSurfaceFile}, and builds the surface from the input values stored in the file, so the solver always uses
 * the values the surface was built with (ARCHITECTURE.md 9.3). A file that fails any check gives no surface and raises
 * {@link #LOAD_FAILED} (an ERROR): until the planned polynomial fallback lands (priority B, M4 plan G20), only MANUAL's
 * preset shot remains for that piece.
 * <p>
 * {@link #matches} and {@link #triggers} compare a surface with the live values: only the rebuild triggers count (Cd,
 * clScale, spin decay, mass, diameter, the event air, and a spin-ratio change over {@link #SPIN_RATIO_TRIGGER}, which
 * covers spinEta and eta0; ARCHITECTURE.md 9.3, SHOT-PHYSICS.md 8.1). The step size is not a trigger (a hub rebuild may
 * use a coarser step than the desktop build). {@link #hashMatches} is the exact identity check.
 * <p>
 * Setup code: load at INIT, never in the loop. The comparisons allocate nothing.
 */
public final class ShotSurfaceLoader {
    /** The alert raised when a committed surface does not load. */
    public static final String LOAD_FAILED = "SHOT_SURFACE_LOAD_FAILED";
    /** Its detail text starts with this. */
    public static final String LOAD_FAILED_TEXT = "Shot surface failed to load: MANUAL preset only";

    /** A spin-ratio change above this posts a rebuild (SHOT-PHYSICS.md 8.1). */
    public static final double SPIN_RATIO_TRIGGER = 0.003;

    /** Trigger bits ({@link #triggers}). */
    public static final int T_CD = 1;
    public static final int T_CL_SCALE = 1 << 1;
    public static final int T_SPIN_DECAY = 1 << 2;
    public static final int T_SPIN_RATIO = 1 << 3;
    public static final int T_MASS = 1 << 4;
    public static final int T_DIAMETER = 1 << 5;
    public static final int T_AIR = 1 << 6;

    private final Alerts alerts;
    private final int loadFailedId;
    private String lastError;
    private boolean lastAirMatches;

    /** Registers {@link #LOAD_FAILED} (construction only). */
    public ShotSurfaceLoader(Alerts alerts) {
        this.alerts = alerts;
        this.loadFailedId = alerts.register(LOAD_FAILED, Alerts.Level.ERROR);
    }

    /**
     * Reads one surface file. {@code ball} gives the fields the file does not store (type, inertia factor, spreads);
     * the stored values give the rest. {@code air} is the live event air: it is never used for the surface, only
     * compared, for Robot Check's "Event air density matches the committed shot surface" step (SHOT-PHYSICS.md 6.4;
     * {@link #lastAirMatches}). Returns null when the file fails a check (the alert is raised, {@link #lastError} says
     * why).
     */
    public ShotSurface load(InputStream in, BallSpec ball, AirSpec air) {
        return load(in, ball, air, "shot surface");
    }

    /** {@link #load} with the asset name for the alert text. */
    public ShotSurface load(InputStream in, BallSpec ball, AirSpec air, String name) {
        try {
            ShotSurfaceFile.Contents c = ShotSurfaceFile.read(in);
            if (BallSpec.pieceIndex(ball.type) != c.piece) {
                throw new ShotSurfaceFile.FormatException("file is for piece " + c.piece + ", the ball is " + ball.type);
            }
            ShotSurface surface = ShotSurfaceFile.toSurface(c, ball);
            lastAirMatches = same(surface.air().rhoKgM3, air.rhoKgM3) && same(surface.air().gMps2, air.gMps2);
            return surface;
        } catch (IOException | RuntimeException e) {
            lastError = name + ": " + e.getMessage();
            lastAirMatches = false;
            alerts.raise(loadFailedId, LOAD_FAILED_TEXT + " (" + lastError + ")");
            return null;
        }
    }

    /** Why the last failed load failed (null = none failed). */
    public String lastError() {
        return lastError;
    }

    /** The last good load's stored air (density and gravity) equals the live event air. */
    public boolean lastAirMatches() {
        return lastAirMatches;
    }

    public int loadFailedAlert() {
        return loadFailedId;
    }

    /** Positions in a trigger-value vector ({@link #values}): the surface inputs a rebuild trigger compares. */
    public static final int V_DIAMETER = 0;
    public static final int V_MASS = 1;
    public static final int V_CD = 2;
    public static final int V_CL_SCALE = 3;
    public static final int V_SPIN_DECAY = 4;
    public static final int V_RHO = 5;
    public static final int V_G = 6;
    public static final int V_SPIN_RATIO = 7;
    public static final int V_SIZE = 8;

    /** True when no rebuild trigger differs between the surface and the live values. */
    public static boolean matches(ShotSurface s, BallSpec ball, AirSpec air, double spinRatio) {
        return triggers(s, ball, air, spinRatio) == 0;
    }

    /** The rebuild triggers that differ between the surface and the live values (0 = none). */
    public static int triggers(ShotSurface s, BallSpec ball, AirSpec air, double spinRatio) {
        double[] ref = new double[V_SIZE];
        double[] live = new double[V_SIZE];
        values(s, ref);
        values(ball, air, spinRatio, live);
        return triggers(ref, live);
    }

    /** The trigger values a surface was built with (allocation-free). */
    public static void values(ShotSurface s, double[] out) {
        values(s.ball(), s.air(), s.spinRatio(), out);
    }

    /** The trigger values of a ball, an air, and a spin ratio (allocation-free). */
    public static void values(BallSpec b, AirSpec a, double spinRatio, double[] out) {
        out[V_DIAMETER] = b.diameterM;
        out[V_MASS] = b.massKg;
        out[V_CD] = b.cd;
        out[V_CL_SCALE] = b.clScale;
        out[V_SPIN_DECAY] = b.spinDecayTauS;
        out[V_RHO] = a.rhoKgM3;
        out[V_G] = a.gMps2;
        out[V_SPIN_RATIO] = spinRatio;
    }

    /**
     * The rebuild triggers that differ between a reference and live values (allocation-free): exact compares, except the
     * spin ratio, which triggers only above {@link #SPIN_RATIO_TRIGGER}.
     */
    public static int triggers(double[] ref, double[] live) {
        int t = 0;
        if (!same(ref[V_CD], live[V_CD])) {
            t |= T_CD;
        }
        if (!same(ref[V_CL_SCALE], live[V_CL_SCALE])) {
            t |= T_CL_SCALE;
        }
        if (!same(ref[V_SPIN_DECAY], live[V_SPIN_DECAY])) {
            t |= T_SPIN_DECAY;
        }
        if (!(Math.abs(ref[V_SPIN_RATIO] - live[V_SPIN_RATIO]) <= SPIN_RATIO_TRIGGER)) {
            t |= T_SPIN_RATIO;
        }
        if (!same(ref[V_MASS], live[V_MASS])) {
            t |= T_MASS;
        }
        if (!same(ref[V_DIAMETER], live[V_DIAMETER])) {
            t |= T_DIAMETER;
        }
        if (!same(ref[V_RHO], live[V_RHO]) || !same(ref[V_G], live[V_G])) {
            t |= T_AIR;
        }
        return t;
    }

    /** True when the surface's input hash equals the hash of {@code liveBlock} (the full identity, step included). */
    public static boolean hashMatches(ShotSurface s, double[] liveBlock) {
        return Arrays.equals(s.inputHashBytes(), ShotSurface.sha256(liveBlock));
    }

    private static boolean same(double a, double b) {
        return Double.doubleToLongBits(a) == Double.doubleToLongBits(b);
    }
}
