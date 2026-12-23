package org.firstinspires.ftc.teamcode.shot;

import java.io.IOException;
import java.io.InputStream;

import org.firstinspires.ftc.teamcode.core.Alerts;

/**
 * Loads the committed shot surfaces, and compares a surface's inputs with the live values. A failed load raises an
 * ERROR alert and leaves the MANUAL preset only.
 */
public final class ShotSurfaceLoader {
    public static final String LOAD_FAILED = "SHOT_SURFACE_LOAD_FAILED";
    public static final String LOAD_FAILED_TEXT = "Shot surface failed to load: MANUAL preset only";

    /** A smaller spin-ratio change does not rebuild. */
    public static final double SPIN_RATIO_TRIGGER = 0.003;

    private final Alerts alerts;
    private final int loadFailedId;

    public ShotSurfaceLoader(Alerts alerts) {
        this.alerts = alerts;
        this.loadFailedId = alerts.register(LOAD_FAILED, Alerts.Level.ERROR);
    }

    /**
     * Reads one file. {@code air} is unused: the file's own air counts. {@code ball} gives the fields the file does not hold. Null (with an alert naming {@code name}) on
     * failure.
     */
    public ShotSurface load(InputStream in, BallSpec ball, AirSpec air, String name) {
        try {
            ShotSurfaceFile.Contents c = ShotSurfaceFile.read(in);
            if (BallSpec.pieceIndex(ball.type) != c.piece) {
                throw new ShotSurfaceFile.FormatException("file is for piece " + c.piece + ", the ball is " + ball.type);
            }
            return ShotSurfaceFile.toSurface(c, ball);
        } catch (IOException | RuntimeException e) {
            return fail(name, e);
        }
    }

    ShotSurface fail(String name, Exception e) {
        alerts.raise(loadFailedId, LOAD_FAILED_TEXT + " (" + name + ": " + e.getMessage() + ")");
        return null;
    }

    /** Positions in a {@link #values} vector. */
    public static final int V_DIAMETER = 0;
    public static final int V_MASS = 1;
    public static final int V_CD = 2;
    public static final int V_CL_SCALE = 3;
    public static final int V_SPIN_DECAY = 4;
    public static final int V_RHO = 5;
    public static final int V_G = 6;
    public static final int V_SPIN_RATIO = 7;
    public static final int V_SIZE = 8;

    /** The values a surface was built with. */
    public static void values(ShotSurface s, double[] out) {
        BallSpec b = s.ball();
        out[V_DIAMETER] = b.diameterM;
        out[V_MASS] = b.massKg;
        out[V_CD] = b.cd;
        out[V_CL_SCALE] = b.clScale;
        out[V_SPIN_DECAY] = b.spinDecayTauS;
        out[V_RHO] = s.air().rhoKgM3;
        out[V_G] = s.air().gMps2;
        out[V_SPIN_RATIO] = s.spinRatio();
    }

    /** True when a rebuild is needed: any value differs, or the spin ratio by more than its trigger. */
    public static boolean differ(double[] ref, double[] live) {
        for (int i = 0; i < V_SPIN_RATIO; i++) {
            if (!same(ref[i], live[i])) {
                return true;
            }
        }
        return !(Math.abs(ref[V_SPIN_RATIO] - live[V_SPIN_RATIO]) <= SPIN_RATIO_TRIGGER);
    }

    private static boolean same(double a, double b) {
        return Double.doubleToLongBits(a) == Double.doubleToLongBits(b);
    }
}
