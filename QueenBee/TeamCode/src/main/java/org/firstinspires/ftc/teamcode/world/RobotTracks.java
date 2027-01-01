package org.firstinspires.ftc.teamcode.world;

import java.util.Arrays;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;

/**
 * Up to {@link #MAX} other robots, each a constant-velocity filter per axis with a kind vote, a confidence, and the time
 * it has been still. Observations come from the webcam ({@link #observe}) and the wall sensors ({@link #observeBeam}).
 * <p>
 * A track seen within {@link #HOLD_S} stays published even when frames that should have seen it did not: a robot close
 * beside us drops out of the narrow view. A track only the wall beams have seen lives {@link #BEAM_LIFE_S}.
 */
public final class RobotTracks {
    /** ln 2: exp(-LN2 t / T) allocates nothing on any JVM; StrictMath.pow does. */
    private static final double LN2 = 0.6931471805599453;

    public static final int MAX = WorldView.MAX_ROBOTS;
    /** Half the diagonal of the largest legal robot, 18 in square (m). */
    public static final double ROBOT_RADIUS_M = 18.0 * 0.0254 / 2.0 * Math.sqrt(2.0);
    /** Acceleration noise (m/s^2). */
    private static final double ACCEL_SIGMA = 2.5;
    /** Below this speed a track counts as still. */
    private static final double STILL_MPS = 0.08;
    private static final double CONF_NEW = 0.4;
    public static final double CONF_PUBLISH = 0.5;
    /** Confidence kept per frame when in view and not seen. */
    private static final double IN_VIEW_MISS_KEEP = 0.75;
    /** A kind vote this strong decides the kind. */
    private static final double KIND_DECIDE = 1.5;
    /** A track's center stays this far inside the walls: no robot center can be closer. */
    public static final double FIELD_CLAMP_M = 0.15;
    /** A track held at the field's edge is a wall seen through a pose error: no robot's center fits there. */
    private static boolean atEdge(double xM, double yM) {
        return !(xM > LO_M && xM < HI_M && yM > LO_M && yM < HI_M);
    }

    private static final double LO_M = FIELD_CLAMP_M;
    private static final double HI_M = FieldConfig.FIELD_SIZE_M - FIELD_CLAMP_M;
    /** Unseen this long, a prediction that runs past the clamp is dropped: held there it would block the wall lane. */
    private static final double DRIFT_DROP_S = 0.25;
    private static final double MAX_SPEED_MPS = 2.5;
    /** Observation-to-track gate, plus 2 sigma. */
    private static final double GATE_M = 0.6;
    /** An unseen track is dropped after this. */
    private static final double LOST_S = 4.0;
    private static final double HOLD_S = 1.0;
    private static final double BEAM_LIFE_S = 0.5;

    /** Position and velocity along one field axis, with their covariance. */
    private static final class Axis {
        final double[] pos = new double[MAX];
        final double[] vel = new double[MAX];
        final double[] pp = new double[MAX];
        final double[] pv = new double[MAX];
        final double[] vv = new double[MAX];

        void start(int i, double z, double r) {
            pos[i] = z;
            vel[i] = 0.0;
            pp[i] = r;
            pv[i] = 0.0;
            vv[i] = 1.0;
        }

        void grow(int i, double dt, double q) {
            double dt2 = dt * dt;
            double dt3 = dt2 * dt;
            double dt4 = dt3 * dt;
            double a = pp[i] + 2.0 * dt * pv[i] + dt2 * vv[i] + q * dt4 / 4.0;
            double b = pv[i] + dt * vv[i] + q * dt3 / 2.0;
            double c = vv[i] + q * dt2;
            pp[i] = a;
            pv[i] = b;
            vv[i] = c;
        }

        /** Folds in position measurement {@code z} with variance {@code r}. */
        void fold(int i, double z, double r) {
            double s = pp[i] + r;
            double kp = pp[i] / s;
            double kv = pv[i] / s;
            double innovation = z - pos[i];
            pos[i] += kp * innovation;
            vel[i] += kv * innovation;
            double npp = (1.0 - kp) * pp[i];
            double npv = (1.0 - kp) * pv[i];
            double nvv = vv[i] - kv * pv[i];
            pp[i] = npp;
            pv[i] = npv;
            vv[i] = nvv;
        }

        boolean outside(int i) {
            return pos[i] < LO_M || pos[i] > HI_M;
        }

        void clamp(int i) {
            pos[i] = Math.max(LO_M, Math.min(HI_M, pos[i]));
        }

        /** Clamps, and takes off any velocity out through the wall. */
        void bound(int i) {
            if (pos[i] < LO_M) {
                pos[i] = LO_M;
                vel[i] = Math.max(0.0, vel[i]);
            } else if (pos[i] > HI_M) {
                pos[i] = HI_M;
                vel[i] = Math.min(0.0, vel[i]);
            }
        }

        void copy(int from, int to) {
            pos[to] = pos[from];
            vel[to] = vel[from];
            pp[to] = pp[from];
            pv[to] = pv[from];
            vv[to] = vv[from];
        }
    }

    private int n;
    private final Axis ax = new Axis();
    private final Axis ay = new Axis();
    private final double[] conf = new double[MAX];
    /** Positive: partner; negative: opponent. */
    private final double[] vote = new double[MAX];
    private final double[] lastSeenS = new double[MAX];
    private final double[] stillS = new double[MAX];
    private final int[] hits = new int[MAX];
    private final boolean[] seenThisFrame = new boolean[MAX];
    /** Never matched a camera observation. */
    private final boolean[] beamOnly = new boolean[MAX];
    private long beamTracks;

    public void clear() {
        n = 0;
    }

    public int size() {
        return n;
    }

    /** Moves every track forward {@code dtS} and drops the lost ones. */
    public void predict(double dtS, double nowS) {
        if (dtS > 0.0) {
            for (int i = 0; i < n; i++) {
                predict(i, dtS, nowS - lastSeenS[i]);
            }
        }
        int i = 0;
        while (i < n) {
            double unseen = nowS - lastSeenS[i];
            if (unseen > LOST_S || conf[i] < 0.1 && unseen > HOLD_S || beamOnly[i] && unseen > BEAM_LIFE_S) {
                remove(i);
            } else {
                i++;
            }
        }
    }

    private void predict(int i, double dtS, double unseen) {
        ax.pos[i] += ax.vel[i] * dtS;
        ay.pos[i] += ay.vel[i] * dtS;
        if (unseen > 0.5) {
            // the velocity fades, so a lost track does not run off across the field
            double fade = StrictMath.exp(-LN2 * dtS);
            ax.vel[i] *= fade;
            ay.vel[i] *= fade;
        }
        if (ax.outside(i) || ay.outside(i)) {
            if (unseen > DRIFT_DROP_S) {
                lastSeenS[i] = Double.NEGATIVE_INFINITY; // dropped by the caller
            }
            ax.clamp(i); // the velocity is kept: a drift that goes on is dropped
            ay.clamp(i);
        }
        capSpeed(i);
        double q = ACCEL_SIGMA * ACCEL_SIGMA;
        ax.grow(i, dtS, q);
        ay.grow(i, dtS, q);
        double speed = Math.sqrt(ax.vel[i] * ax.vel[i] + ay.vel[i] * ay.vel[i]);
        stillS[i] = speed < STILL_MPS ? stillS[i] + dtS : 0.0;
    }

    /** Starts a frame: nothing seen yet. */
    public void beginFrame() {
        Arrays.fill(seenThisFrame, false);
    }

    /**
     * One camera observation; {@code kindHint} is a {@link TrackKind} ordinal or -1, {@code priorVote} the AUTO half
     * prior (+ partner, - opponent). Returns the track index, or -1.
     */
    public int observe(double ox, double oy, double sigmaM, int kindHint, double priorVote, double nowS) {
        double r = sigmaM * sigmaM;
        int i = nearest(ox, oy, true);
        if (i >= 0) {
            fold(i, ox, oy, r);
            conf[i] += 0.3 * (1.0 - conf[i]);
            hits[i]++;
        } else {
            i = n < MAX ? n++ : weakest();
            if (i < 0) {
                return -1;
            }
            start(i, ox, oy, r, CONF_NEW, 0.0, 1);
        }
        beamOnly[i] = false;
        if (kindHint == TrackKind.PARTNER.ordinal()) {
            vote[i] += 1.0;
        } else if (kindHint == TrackKind.OPPONENT.ordinal()) {
            vote[i] -= 1.0;
        }
        addVote(i, priorVote);
        lastSeenS[i] = nowS;
        seenThisFrame[i] = true;
        bound(i);
        return i;
    }

    /**
     * One wall-beam observation: updates the nearest track, or starts a beam-only one that is published at once (the
     * evidence was already confirmed on two samples), its kind decided by the sign of {@code priorVote}. Returns the
     * track index, or -1 when every slot holds a track seen within the hold.
     */
    public int observeBeam(double ox, double oy, double sigmaM, double priorVote, double nowS) {
        double r = sigmaM * sigmaM;
        int i = nearest(ox, oy, false);
        if (i >= 0) {
            fold(i, ox, oy, r);
            addVote(i, priorVote);
            conf[i] = Math.max(conf[i], CONF_PUBLISH);
            hits[i] = Math.max(hits[i], 2);
        } else {
            i = n < MAX ? n++ : replaceable(nowS);
            if (i < 0) {
                return -1;
            }
            start(i, ox, oy, r, CONF_PUBLISH, Math.signum(priorVote) * KIND_DECIDE, 2);
            seenThisFrame[i] = false;
            beamOnly[i] = true;
            beamTracks++;
        }
        lastSeenS[i] = nowS;
        bound(i);
        return i;
    }

    private int nearest(double ox, double oy, boolean skipSeen) {
        int best = -1;
        double bestD2 = Double.POSITIVE_INFINITY;
        for (int i = 0; i < n; i++) {
            if (skipSeen && seenThisFrame[i]) {
                continue;
            }
            double ex = ox - ax.pos[i];
            double ey = oy - ay.pos[i];
            double d2 = ex * ex + ey * ey;
            double gate = GATE_M + 2.0 * sigma(i);
            if (d2 <= gate * gate && d2 < bestD2) {
                bestD2 = d2;
                best = i;
            }
        }
        return best;
    }

    private double sigma(int i) {
        return Math.sqrt(0.5 * (ax.pp[i] + ay.pp[i]));
    }

    private void start(int i, double ox, double oy, double r, double c, double v, int h) {
        ax.start(i, ox, r);
        ay.start(i, oy, r);
        conf[i] = c;
        vote[i] = v;
        stillS[i] = 0.0;
        hits[i] = h;
    }

    private void addVote(int i, double v) {
        vote[i] = Math.max(-5.0, Math.min(5.0, vote[i] + v));
    }

    private void fold(int i, double ox, double oy, double r) {
        ax.fold(i, ox, r);
        ay.fold(i, oy, r);
        bound(i);
    }

    private void bound(int i) {
        ax.bound(i);
        ay.bound(i);
        capSpeed(i);
    }

    private void capSpeed(int i) {
        double sp = Math.sqrt(ax.vel[i] * ax.vel[i] + ay.vel[i] * ay.vel[i]);
        if (sp > MAX_SPEED_MPS) {
            double k = MAX_SPEED_MPS / sp;
            ax.vel[i] *= k;
            ay.vel[i] *= k;
        }
    }

    /** A track in view that no observation matched this frame loses confidence. */
    public void missedInView(int i) {
        if (!seenThisFrame[i]) {
            conf[i] *= IN_VIEW_MISS_KEEP;
        }
    }

    private int weakest() {
        int w = -1;
        double c = 0.3;
        for (int i = 0; i < n; i++) {
            if (conf[i] < c) {
                c = conf[i];
                w = i;
            }
        }
        return w;
    }

    /** The slot a beam track may take when all are full: the weakest track, else the longest unseen past the hold. */
    private int replaceable(double nowS) {
        int w = weakest();
        if (w >= 0) {
            return w;
        }
        double oldest = HOLD_S;
        for (int i = 0; i < n; i++) {
            if (nowS - lastSeenS[i] > oldest) {
                oldest = nowS - lastSeenS[i];
                w = i;
            }
        }
        return w;
    }

    private void remove(int i) {
        int last = --n;
        if (i != last) {
            ax.copy(last, i);
            ay.copy(last, i);
            conf[i] = conf[last];
            vote[i] = vote[last];
            lastSeenS[i] = lastSeenS[last];
            stillS[i] = stillS[last];
            hits[i] = hits[last];
            seenThisFrame[i] = seenThisFrame[last];
            beamOnly[i] = beamOnly[last];
        }
    }

    public TrackKind kind(int i) {
        if (vote[i] >= KIND_DECIDE) {
            return TrackKind.PARTNER;
        }
        if (vote[i] <= -KIND_DECIDE) {
            return TrackKind.OPPONENT;
        }
        return TrackKind.UNKNOWN;
    }

    /** Copies the confident tracks, and those seen within the hold before {@code nowS}, into {@code out}. */
    public void publish(WorldTable out, double nowS) {
        int k = 0;
        for (int i = 0; i < n; i++) {
            if (atEdge(ax.pos[i], ay.pos[i]) || hits[i] < 2 || conf[i] < CONF_PUBLISH && !(nowS - lastSeenS[i] <= HOLD_S)) {
                continue;
            }
            out.robotX[k] = ax.pos[i];
            out.robotY[k] = ay.pos[i];
            out.robotVx[k] = ax.vel[i];
            out.robotVy[k] = ay.vel[i];
            out.robotRadius[k] = ROBOT_RADIUS_M;
            out.robotSigma[k] = sigma(i);
            out.robotKind[k] = kind(i);
            out.robotConf[k] = conf[i];
            out.robotStationaryS[k] = stillS[i];
            k++;
        }
        out.robotCount = k;
    }

    public double x(int i) {
        return ax.pos[i];
    }

    public double y(int i) {
        return ay.pos[i];
    }

    public double conf(int i) {
        return conf[i];
    }

    public double lastSeenS(int i) {
        return lastSeenS[i];
    }

    /** Track {@code i} has been seen by the wall beams only. */
    public boolean beamOnly(int i) {
        return beamOnly[i];
    }

    /** Beam-only tracks started since construction. */
    public long beamTracks() {
        return beamTracks;
    }
}
