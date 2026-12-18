package org.firstinspires.ftc.teamcode.world;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;

/**
 * Up to {@link #MAX} other robots (partner and two opponents; AUTONOMY.md 4.2), each a constant-velocity filter per axis
 * (position and velocity, a 2 x 2 covariance per axis) with a kind vote, a confidence, the time last seen, and the time
 * it has been still. Observations come from the webcam's free-space clusters and signs, and from the wall beams
 * ({@link #observeBeam}: a reading shorter than the static field explains, {@code WallEvidence}). In AUTO a track on our
 * half is the partner and one on theirs an opponent (G402 keeps opponents off our half).
 * <ul>
 *   <li><b>Keep-alive:</b> a track seen within {@code World.ROBOT_HOLD_S} stays published even when frames that should
 *   have seen it did not (a robot close beside us drops out of the 25 deg view, or is lost in a merge); only after the
 *   hold do in-view misses remove it.</li>
 *   <li><b>Beam tracks:</b> a track that only the wall beams have seen is UNKNOWN (in AUTO, the half prior decides it:
 *   the partner on our half, an opponent on theirs) and short-lived: it is dropped
 *   {@code World.WALL_ROBOT_LIFE_S} after its last beam reading. A camera observation that matches it makes it a normal
 *   track.</li>
 *   <li><b>Field bounds:</b> a track's center stays at least {@link #FIELD_CLAMP_M} inside the walls and its speed under
 *   {@link #MAX_SPEED_MPS}, so a lost track never runs off the field and holds a slot there.</li>
 * </ul>
 * Pure, allocation-free.
 */
public final class RobotTracks {
    /** ln 2: half-life decays use exp(-LN2 t / T), which allocates nothing on any JVM (StrictMath.pow does). */
    private static final double LN2 = 0.6931471805599453;

    public static final int MAX = WorldView.MAX_ROBOTS;
    /** The manual's largest robot is 18 in square: half its diagonal (m). */
    public static final double ROBOT_RADIUS_M = 18.0 * 0.0254 / 2.0 * Math.sqrt(2.0);
    /** Acceleration noise (m/s^2) of the constant-velocity model [est]. */
    public static final double ACCEL_SIGMA = 2.5;
    /** Below this speed (m/s) a track counts as still. */
    public static final double STILL_MPS = 0.08;
    /** Confidence of a new track, the publish threshold, and the per-frame loss when in view and not seen. */
    public static final double CONF_NEW = 0.4;
    public static final double CONF_PUBLISH = 0.5;
    public static final double IN_VIEW_MISS_KEEP = 0.75;
    /** A kind vote this strong decides the kind. */
    public static final double KIND_DECIDE = 1.5;
    /** A track's center stays this far inside the walls (m): no robot center can be closer. */
    public static final double FIELD_CLAMP_M = 0.15;
    /**
     * A track unseen this long (s) whose prediction runs past {@link #FIELD_CLAMP_M} is dropped, not clamped: the
     * constant-velocity guess has run into the wall, and a robot held there would block the wall lane for nothing.
     */
    public static final double DRIFT_DROP_S = 0.25;
    /** A track's speed is capped here (m/s): no FTC robot drives faster. */
    public static final double MAX_SPEED_MPS = 2.5;

    private int n;
    private final double[] x = new double[MAX];
    private final double[] y = new double[MAX];
    private final double[] vx = new double[MAX];
    private final double[] vy = new double[MAX];
    // Per axis covariance [pp, pv, vv].
    private final double[] pxx = new double[MAX];
    private final double[] pxv = new double[MAX];
    private final double[] pvv = new double[MAX];
    private final double[] pyy = new double[MAX];
    private final double[] pyv = new double[MAX];
    private final double[] pww = new double[MAX];
    private final double[] conf = new double[MAX];
    private final double[] vote = new double[MAX];
    private final double[] lastSeenS = new double[MAX];
    private final double[] stillS = new double[MAX];
    private final int[] hits = new int[MAX];
    private final boolean[] seenThisFrame = new boolean[MAX];
    /** Seen by the wall beams only (never matched a camera observation). */
    private final boolean[] beamOnly = new boolean[MAX];

    private double gateM = 0.6;
    private double lostS = 4.0;
    private double holdS = 1.0;
    private double beamLifeS = 0.5;
    private long beamTracks;

    public void setParams(double gateM, double lostS) {
        this.gateM = gateM;
        this.lostS = Math.max(0.1, lostS);
    }

    /**
     * The keep-alive hold ({@code World.ROBOT_HOLD_S}) and the life of a beam-only track
     * ({@code World.WALL_ROBOT_LIFE_S}), seconds.
     */
    public void setHold(double holdS, double beamLifeS) {
        this.holdS = Math.max(0.0, holdS);
        this.beamLifeS = Math.max(0.05, beamLifeS);
    }

    public void clear() {
        n = 0;
    }

    public int size() {
        return n;
    }

    /** Moves every track forward {@code dtS}; drops the ones unseen for {@code World.ROBOT_LOST_S}. */
    public void predict(double dtS, double nowS) {
        if (dtS > 0.0) {
            double q = ACCEL_SIGMA * ACCEL_SIGMA;
            double dt2 = dtS * dtS;
            double dt3 = dt2 * dtS;
            double dt4 = dt3 * dtS;
            // Velocity fades while unseen, so a lost track does not run off across the field.
            for (int i = 0; i < n; i++) {
                x[i] += vx[i] * dtS;
                y[i] += vy[i] * dtS;
                double unseen = nowS - lastSeenS[i];
                if (unseen > 0.5) {
                    double fade = StrictMath.exp(-LN2 * (dtS / 1.0));
                    vx[i] *= fade;
                    vy[i] *= fade;
                }
                if (outside(i)) {
                    if (unseen > DRIFT_DROP_S) {
                        lastSeenS[i] = Double.NEGATIVE_INFINITY;   // a prediction run into the wall: dropped below
                    }
                    clampPosition(i);                      // the velocity is kept: a drift that goes on is dropped
                }
                capSpeed(i);
                double a = pxx[i] + 2.0 * dtS * pxv[i] + dt2 * pvv[i] + q * dt4 / 4.0;
                double b = pxv[i] + dtS * pvv[i] + q * dt3 / 2.0;
                double c = pvv[i] + q * dt2;
                pxx[i] = a;
                pxv[i] = b;
                pvv[i] = c;
                a = pyy[i] + 2.0 * dtS * pyv[i] + dt2 * pww[i] + q * dt4 / 4.0;
                b = pyv[i] + dtS * pww[i] + q * dt3 / 2.0;
                c = pww[i] + q * dt2;
                pyy[i] = a;
                pyv[i] = b;
                pww[i] = c;
                double speed = Math.sqrt(vx[i] * vx[i] + vy[i] * vy[i]);
                stillS[i] = speed < STILL_MPS ? stillS[i] + dtS : 0.0;
            }
        }
        int i = 0;
        while (i < n) {
            double unseen = nowS - lastSeenS[i];
            if (unseen > lostS || conf[i] < 0.1 && unseen > holdS || beamOnly[i] && unseen > beamLifeS) {
                remove(i);
            } else {
                i++;
            }
        }
    }

    /** Starts a frame: nothing seen yet. */
    public void beginFrame() {
        for (int i = 0; i < n; i++) {
            seenThisFrame[i] = false;
        }
    }

    /**
     * One observation at (x, y) with sigma {@code sigmaM}; {@code kindHint} a {@link TrackKind} ordinal or -1;
     * {@code priorVote} the AUTO half prior (+1 partner, -1 opponent, 0 none). Returns the track index, or -1.
     */
    public int observe(double ox, double oy, double sigmaM, int kindHint, double priorVote, double nowS) {
        int best = -1;
        double bestD2 = Double.POSITIVE_INFINITY;
        for (int i = 0; i < n; i++) {
            if (seenThisFrame[i]) {
                continue;
            }
            double ex = ox - x[i];
            double ey = oy - y[i];
            double d2 = ex * ex + ey * ey;
            double s = Math.sqrt(0.5 * (pxx[i] + pyy[i]));
            double gate = gateM + 2.0 * s;
            if (d2 <= gate * gate && d2 < bestD2) {
                bestD2 = d2;
                best = i;
            }
        }
        double r = sigmaM * sigmaM;
        if (best < 0) {
            if (n < MAX) {
                best = n++;
            } else {
                best = weakest();
                if (best < 0) {
                    return -1;
                }
            }
            x[best] = ox;
            y[best] = oy;
            vx[best] = 0.0;
            vy[best] = 0.0;
            pxx[best] = r;
            pxv[best] = 0.0;
            pvv[best] = 1.0;
            pyy[best] = r;
            pyv[best] = 0.0;
            pww[best] = 1.0;
            conf[best] = CONF_NEW;
            vote[best] = 0.0;
            stillS[best] = 0.0;
            hits[best] = 1;
            beamOnly[best] = false;
        } else {
            beamOnly[best] = false;
            fold(best, ox, oy, r);
            conf[best] += 0.3 * (1.0 - conf[best]);
            hits[best]++;
        }
        if (kindHint == TrackKind.PARTNER.ordinal()) {
            vote[best] += 1.0;
        } else if (kindHint == TrackKind.OPPONENT.ordinal()) {
            vote[best] -= 1.0;
        }
        vote[best] += priorVote;
        vote[best] = Math.max(-5.0, Math.min(5.0, vote[best]));
        lastSeenS[best] = nowS;
        seenThisFrame[best] = true;
        bound(best);
        return best;
    }

    /**
     * One wall-beam observation of a robot center at (x, y) with sigma {@code sigmaM} ({@code WallEvidence}): it
     * updates the nearest track within the gate (a beam never votes on the kind), or starts a beam-only UNKNOWN track
     * that is published at once (the evidence was already confirmed on two samples) and dropped
     * {@code World.WALL_ROBOT_LIFE_S} after its last beam reading. Returns the track index, or -1 (every slot holds a
     * track seen within the hold).
     */
    public int observeBeam(double ox, double oy, double sigmaM, double nowS) {
        return observeBeam(ox, oy, sigmaM, 0.0, nowS);
    }

    /**
     * As {@link #observeBeam(double, double, double, double)} with the AUTO half prior {@code priorVote} (+ partner,
     * - opponent, 0 none; the camera's {@link #observe} prior): it adds to a matched track's vote, and a new beam-only
     * track starts decided by its sign (G402: in AUTO a robot on our half is the partner, one on theirs an opponent).
     */
    public int observeBeam(double ox, double oy, double sigmaM, double priorVote, double nowS) {
        int best = -1;
        double bestD2 = Double.POSITIVE_INFINITY;
        for (int i = 0; i < n; i++) {
            double ex = ox - x[i];
            double ey = oy - y[i];
            double d2 = ex * ex + ey * ey;
            double s = Math.sqrt(0.5 * (pxx[i] + pyy[i]));
            double gate = gateM + 2.0 * s;
            if (d2 <= gate * gate && d2 < bestD2) {
                bestD2 = d2;
                best = i;
            }
        }
        double r = sigmaM * sigmaM;
        if (best >= 0) {
            fold(best, ox, oy, r);
            vote[best] = Math.max(-5.0, Math.min(5.0, vote[best] + priorVote));
            conf[best] = Math.max(conf[best], CONF_PUBLISH);
            hits[best] = Math.max(hits[best], 2);
            lastSeenS[best] = nowS;
            bound(best);
            return best;
        }
        if (n < MAX) {
            best = n++;
        } else {
            best = replaceable(nowS);
            if (best < 0) {
                return -1;
            }
        }
        x[best] = ox;
        y[best] = oy;
        vx[best] = 0.0;
        vy[best] = 0.0;
        pxx[best] = r;
        pxv[best] = 0.0;
        pvv[best] = 1.0;
        pyy[best] = r;
        pyv[best] = 0.0;
        pww[best] = 1.0;
        conf[best] = CONF_PUBLISH;
        vote[best] = Math.signum(priorVote) * KIND_DECIDE;
        stillS[best] = 0.0;
        hits[best] = 2;
        lastSeenS[best] = nowS;
        seenThisFrame[best] = false;
        beamOnly[best] = true;
        bound(best);
        beamTracks++;
        return best;
    }

    /** A slot a beam track may take when all are full: the weakest track, else the longest unseen past the hold. */
    private int replaceable(double nowS) {
        int w = weakest();
        if (w >= 0) {
            return w;
        }
        double oldest = holdS;
        for (int i = 0; i < n; i++) {
            if (nowS - lastSeenS[i] > oldest) {
                oldest = nowS - lastSeenS[i];
                w = i;
            }
        }
        return w;
    }

    /** Keeps track {@code i} inside the field (and its outward velocity off) and under the speed cap. */
    private boolean outside(int i) {
        double lo = FIELD_CLAMP_M;
        double hi = FieldConfig.FIELD_SIZE_M - FIELD_CLAMP_M;
        return x[i] < lo || x[i] > hi || y[i] < lo || y[i] > hi;
    }

    private void clampPosition(int i) {
        double lo = FIELD_CLAMP_M;
        double hi = FieldConfig.FIELD_SIZE_M - FIELD_CLAMP_M;
        x[i] = Math.max(lo, Math.min(hi, x[i]));
        y[i] = Math.max(lo, Math.min(hi, y[i]));
    }

    private void capSpeed(int i) {
        double sp = Math.sqrt(vx[i] * vx[i] + vy[i] * vy[i]);
        if (sp > MAX_SPEED_MPS) {
            double k = MAX_SPEED_MPS / sp;
            vx[i] *= k;
            vy[i] *= k;
        }
    }

    /** A measured track: inside the clamp, no velocity out through a wall, and the speed cap. */
    private void bound(int i) {
        double lo = FIELD_CLAMP_M;
        double hi = FieldConfig.FIELD_SIZE_M - FIELD_CLAMP_M;
        if (x[i] < lo) {
            x[i] = lo;
            vx[i] = Math.max(0.0, vx[i]);
        } else if (x[i] > hi) {
            x[i] = hi;
            vx[i] = Math.min(0.0, vx[i]);
        }
        if (y[i] < lo) {
            y[i] = lo;
            vy[i] = Math.max(0.0, vy[i]);
        } else if (y[i] > hi) {
            y[i] = hi;
            vy[i] = Math.min(0.0, vy[i]);
        }
        capSpeed(i);
    }

    /** The position fold of one measurement (variance {@code r}) into track {@code best}, per axis. */
    private void fold(int best, double ox, double oy, double r) {
        // Position measurement per axis: K = P H' / (H P H' + R), H = [1 0].
        double sx = pxx[best] + r;
        double kp = pxx[best] / sx;
        double kv = pxv[best] / sx;
        double ix = ox - x[best];
        x[best] += kp * ix;
        vx[best] += kv * ix;
        double npp = (1.0 - kp) * pxx[best];
        double npv = (1.0 - kp) * pxv[best];
        double nvv = pvv[best] - kv * pxv[best];
        pxx[best] = npp;
        pxv[best] = npv;
        pvv[best] = nvv;
        double sy = pyy[best] + r;
        kp = pyy[best] / sy;
        kv = pyv[best] / sy;
        double iy = oy - y[best];
        y[best] += kp * iy;
        vy[best] += kv * iy;
        npp = (1.0 - kp) * pyy[best];
        npv = (1.0 - kp) * pyv[best];
        nvv = pww[best] - kv * pyv[best];
        pyy[best] = npp;
        pyv[best] = npv;
        pww[best] = nvv;
        bound(best);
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

    private void remove(int i) {
        int l = n - 1;
        if (i != l) {
            x[i] = x[l];
            y[i] = y[l];
            vx[i] = vx[l];
            vy[i] = vy[l];
            pxx[i] = pxx[l];
            pxv[i] = pxv[l];
            pvv[i] = pvv[l];
            pyy[i] = pyy[l];
            pyv[i] = pyv[l];
            pww[i] = pww[l];
            conf[i] = conf[l];
            vote[i] = vote[l];
            lastSeenS[i] = lastSeenS[l];
            stillS[i] = stillS[l];
            hits[i] = hits[l];
            seenThisFrame[i] = seenThisFrame[l];
            beamOnly[i] = beamOnly[l];
        }
        n = l;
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

    /** Copies the confident tracks into {@code out} (as of {@code Double.NEGATIVE_INFINITY}: no keep-alive). */
    public void publish(WorldTable out) {
        publish(out, Double.NEGATIVE_INFINITY);
    }

    /** Copies the confident tracks, and those seen within the keep-alive hold before {@code nowS}, into {@code out}. */
    public void publish(WorldTable out, double nowS) {
        int k = 0;
        for (int i = 0; i < n; i++) {
            if (hits[i] < 2 || conf[i] < CONF_PUBLISH && !(nowS - lastSeenS[i] <= holdS)) {
                continue;
            }
            out.robotX[k] = x[i];
            out.robotY[k] = y[i];
            out.robotVx[k] = vx[i];
            out.robotVy[k] = vy[i];
            out.robotRadius[k] = ROBOT_RADIUS_M;
            out.robotSigma[k] = Math.sqrt(0.5 * (pxx[i] + pyy[i]));
            out.robotKind[k] = kind(i);
            out.robotConf[k] = conf[i];
            out.robotStationaryS[k] = stillS[i];
            k++;
        }
        out.robotCount = k;
    }

    public double x(int i) {
        return x[i];
    }

    public double y(int i) {
        return y[i];
    }

    public double conf(int i) {
        return conf[i];
    }

    public double stillS(int i) {
        return stillS[i];
    }

    public double lastSeenS(int i) {
        return lastSeenS[i];
    }

    /** Track {@code i} has been seen by the wall beams only. */
    public boolean beamOnly(int i) {
        return beamOnly[i];
    }

    /** Beam-only tracks started since construction (logs, tests). */
    public long beamTracks() {
        return beamTracks;
    }
}
