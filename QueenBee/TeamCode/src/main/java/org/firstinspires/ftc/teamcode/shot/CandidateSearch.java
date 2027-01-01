package org.firstinspires.ftc.teamcode.shot;

import org.firstinspires.ftc.teamcode.config.generated.QbConfig;

/**
 * Finds the ground elevation with the best score, the smaller of the lateral and vertical margins in sigmas: an even
 * scan, then 2 golden-section steps around the best. One surface lookup and no library trigonometry per candidate.
 */
final class CandidateSearch {
    private static final int MAX_CAND = 24;
    /** The longest flight accepted (s); the check's 250 steps of 5 ms cover 1.25 s. */
    private static final double TOF_MAX_S = 1.2;
    private static final double COLD_LO_RAD = Math.toRadians(15.0);
    private static final double COLD_HI_RAD = Math.toRadians(85.0);
    /** The golden ratio's small part. */
    private static final double GOLD = 0.3819660112501051;

    /** Surface lookups this loop. */
    int lookups;

    private final ShotParams p;
    private final LaunchModel launch;
    private final ShotTrim trims;
    private final ShotUncertainty unc;
    private final ApertureCheck aperture;

    private ShotInputs in;
    private double tauS;
    private boolean cameraAim;
    private double extraAz;
    private double extraRange;

    private ShotTarget target;
    private double sinHoodLo;
    private double sinHoodHi;
    private double sinBetaMin;
    /** Kept inside the descent limits, so hood noise never carries the chosen arc over one. */
    private double descentRoom;
    private double measuredHoodSin;

    private final SurfaceSample cursor = new SurfaceSample();
    private final ShotUncertainty.Budget budget = new ShotUncertainty.Budget();
    private final ApertureCheck.Result margins = new ApertureCheck.Result();
    private final double[] sc = new double[2];

    private final boolean[] ok = new boolean[MAX_CAND];
    /** The command keeps this far over the descent limit, so sensor noise cannot drop the checked shot under it. */
    static final double DESCENT_MARGIN_RAD = Math.toRadians(8.0);
    /** The elevation in use keeps this smaller margin, so it does not flip in and out of the limit. */
    static final double KEEP_MARGIN_RAD = 0.5 * DESCENT_MARGIN_RAD;
    /** A volley is under way: a warm search keeps its elevation while that can still be shot. */
    boolean lockElevation;
    private int keep;
    private final double[] score = new double[MAX_CAND];
    private final double[] theta = new double[MAX_CAND];
    private final double[] vs = new double[MAX_CAND];
    private final double[] hoodSin = new double[MAX_CAND];
    private final double[] vertPlus = new double[MAX_CAND];
    private final double[] vertMinus = new double[MAX_CAND];
    private final double[] vg = new double[MAX_CAND];
    private final double[] tof = new double[MAX_CAND];
    private final double[] descent = new double[MAX_CAND];
    private final double[] arrive = new double[MAX_CAND];
    private final double[] dzdv = new double[MAX_CAND];
    private final double[] dzdth = new double[MAX_CAND];

    CandidateSearch(ShotParams p, LaunchModel launch, ShotTrim trims, ShotUncertainty unc, ApertureCheck aperture) {
        this.p = p;
        this.launch = launch;
        this.trims = trims;
        this.unc = unc;
        this.aperture = aperture;
    }

    void beginLoop(ShotInputs in, double tauS, boolean cameraAim) {
        this.in = in;
        this.tauS = tauS;
        this.cameraAim = cameraAim;
        extraAz = 0.0;
        extraRange = 0.0;
    }

    /** The aim cross-check's disagreement, added to the error budget. */
    void widen(double azRad, double rangeM) {
        extraAz = azRad;
        extraRange = rangeM;
    }

    /** The hood limits as launch elevations; {@code hoodRad} is the hood now, for the tie-break. */
    void beginPiece(ShotTarget target, PieceSolve s, double hoodRad) {
        this.target = target;
        descentRoom = s.lob() ? 0.0 : p.sigmaHoodRad;
        double dAlpha = p.dalphaRad(s.piece);
        double hoodHi = s.lob() ? QbConfig.Hood.STOP_HIGH_RAD : QbConfig.Hood.SOFT_HIGH_RAD;
        sinHoodLo = StrictMath.sin(ReleaseGeometry.elevationRad(s.piece, QbConfig.Hood.SOFT_LOW_RAD) + dAlpha);
        sinHoodHi = StrictMath.sin(ReleaseGeometry.elevationRad(s.piece, hoodHi) + dAlpha);
        sinBetaMin = StrictMath.sin(target.betaMinRad);
        measuredHoodSin = StrictMath.sin(ReleaseGeometry.elevationRad(s.piece, hoodRad) + dAlpha);
    }

    /** The wheel speed available (rad/s of the main shaft) at the battery voltage. */
    double wheelMax() {
        double free = QbConfig.Shooter.MOTOR_FREE_RAD_PER_S * QbConfig.Shooter.MAIN_PER_MOTOR_RATIO;
        double scale = in.batteryValid && in.batteryV > 0.0 ? Math.min(1.0, in.batteryV / 12.0) : 1.0;
        return p.wheelMaxFrac * free * scale;
    }

    /**
     * The best candidate's index, or -1. A cold search scans 15 to 85 deg, a warm one around {@code warmTheta}. With
     * {@code hold}, near ties go to the slower and then the nearer shot, and a warm search keeps {@code warmTheta}
     * unless the best is clearly better.
     */
    int search(PieceSolve s, boolean cold, double warmTheta, boolean hold) {
        s.surface.prepare(s.rangeM, s.dz, cursor);
        if (!cursor.preparedOk()) {
            s.bits |= cursor.prepReason;
            return -1;
        }
        int n;
        double lo;
        double step;
        if (cold) {
            n = Math.max(2, Math.min(p.coldCount, MAX_CAND - 2));
            lo = COLD_LO_RAD;
            step = (COLD_HI_RAD - COLD_LO_RAD) / (n - 1);
        } else {
            n = Math.min(2 * (int) Math.round(p.warmSpanRad / p.warmStepRad) + 1, MAX_CAND - 2);
            step = p.warmStepRad;
            lo = warmTheta - n / 2 * step;
        }
        keep = hold && !cold ? n / 2 : -1;
        int best = -1;
        for (int i = 0; i < n; i++) {
            evaluate(s, i, lo + i * step);
            if (ok[i] && (best < 0 || better(i, best, hold))) {
                best = i;
            }
        }
        if (best < 0) {
            return -1;
        }
        boolean edge = best == 0 || best == n - 1;
        s.edge = !cold && edge;
        if (!edge) {
            best = golden(s, best, n, hold);
        }
        if (keep >= 0 && ok[keep] && best != keep
                && (lockElevation || score[best] < score[keep] + p.hysteresisScore)) {
            best = keep;
            s.edge = false; // staying put needs no cold restart
        }
        return best;
    }

    private int golden(PieceSolve s, int best, int n, boolean hold) {
        double a = theta[best - 1];
        double b = theta[best];
        double c = theta[best + 1];
        for (int g = n; g < n + 2; g++) {
            double x = (c - b) >= (b - a) ? b + GOLD * (c - b) : b - GOLD * (b - a);
            evaluate(s, g, x);
            if (ok[g] && better(g, best, hold)) {
                if (x > b) {
                    a = b;
                } else {
                    c = b;
                }
                b = x;
                best = g;
            } else if (x > b) {
                c = x;
            } else {
                a = x;
            }
        }
        return best;
    }

    private boolean better(int i, int j, boolean breakTies) {
        if (!breakTies) {
            return score[i] > score[j];
        }
        double di = score[i] - score[j];
        if (di > p.tieScore) {
            return true;
        }
        if (di < -p.tieScore) {
            return false;
        }
        if (vs[i] != vs[j]) {
            return vs[i] < vs[j];
        }
        return Math.abs(hoodSin[i] - measuredHoodSin) < Math.abs(hoodSin[j] - measuredHoodSin);
    }

    /** Scores one elevation into slot {@code i}, or adds why it cannot be shot to the piece's bits. */
    private void evaluate(PieceSolve s, int i, double thetaG) {
        theta[i] = thetaG;
        ok[i] = false;
        score[i] = Double.NEGATIVE_INFINITY;
        lookups++;
        if (!s.surface.lookup(cursor, thetaG)) {
            s.bits |= cursor.reason;
            return;
        }
        if (cursor.descentRad < target.descentMinRad + (i == keep ? KEEP_MARGIN_RAD : DESCENT_MARGIN_RAD)
                || cursor.descentRad > target.descentMaxRad - descentRoom) {
            s.bits |= NoShotReason.DESCENT;
            return;
        }
        if (cursor.arriveMps > target.arriveMaxMps) {
            s.bits |= NoShotReason.ARRIVAL;
            return;
        }
        if (cursor.tofS > TOF_MAX_S) {
            s.bits |= NoShotReason.OUT_OF_RANGE_FAR;
            return;
        }
        ShotMath.sinCos(thetaG, sc);
        double speed = cursor.vgMps;
        double usx = speed * sc[0] * s.cosPhi - s.vLx;
        double usy = speed * sc[0] * s.sinPhi - s.vLy;
        double usz = speed * sc[1] - s.vLz;
        double rel = Math.sqrt(usx * usx + usy * usy + usz * usz);
        double sinA = usz / rel;
        if (sinA < sinHoodLo) {
            s.bits |= NoShotReason.HOOD_LIMIT_LOW;
            return;
        }
        if (sinA > sinHoodHi) {
            s.bits |= NoShotReason.HOOD_LIMIT_HIGH;
            return;
        }
        double wheel = wheelFor(s, rel);
        if (!(wheel > 0.0) || wheel > wheelMax()) {
            s.bits |= NoShotReason.WHEEL_LIMIT;
            return;
        }
        ShotMath.sinCos(cursor.descentRad, sc);
        double cd = sc[0];
        double sd = sc[1];
        double ux = cd * s.cosPhi;
        double uy = cd * s.sinPhi;
        double uz = -sd;
        if (-(ux * target.normal.x + uy * target.normal.y + uz * target.normal.z) < sinBetaMin) {
            s.bits |= NoShotReason.OFF_AXIS;
            return;
        }
        aperture.margins(target, s.px + s.dx, s.py + s.dy, s.pz + s.dz, ux, uy, uz, s.surface.ball().radiusM, margins);
        unc.budget(in, s.piece, tauS, cursor.tofS, s.rangeM, s.cosPhi, s.sinPhi, cd, sd, speed, cursor.dzdvS,
                cursor.dzdthM, s.vLx, s.vLy, cameraAim, extraAz, extraRange, s.lob(), budget);
        double mLat = Math.min(margins.mLatPlus, margins.mLatMinus);
        double mVert = Math.min(margins.mVertPlus, margins.mVertMinus);
        double value = Math.min(mLat / budget.sigmaLatM, mVert / budget.sigmaVertM);
        if (!Double.isFinite(value)) {
            return;
        }
        ok[i] = true;
        score[i] = value;
        vs[i] = rel;
        hoodSin[i] = sinA;
        vertPlus[i] = margins.mVertPlus;
        vertMinus[i] = margins.mVertMinus;
        vg[i] = speed;
        tof[i] = cursor.tofS;
        descent[i] = cursor.descentRad;
        arrive[i] = cursor.arriveMps;
        dzdv[i] = cursor.dzdvS;
        dzdth[i] = cursor.dzdthM;
    }

    private double wheelFor(PieceSolve s, double relSpeed) {
        return launch.wheelFor(s.piece, trims.commandSpeed(relSpeed, s.piece, s.raised, s.rangeM), s.feedMps);
    }

    double score(int i) {
        return score[i];
    }

    /** Copies candidate {@code i} into the piece's solve, with its launch velocity and wheel speed. */
    void take(int i, PieceSolve s) {
        s.thetaG = theta[i];
        s.score = score[i];
        s.vg = vg[i];
        s.tof = tof[i];
        s.descent = descent[i];
        s.arrive = arrive[i];
        s.dzdv = dzdv[i];
        s.dzdth = dzdth[i];
        s.mVertPlus = vertPlus[i];
        s.mVertMinus = vertMinus[i];
        ShotMath.sinCos(s.thetaG, sc);
        s.usx = s.vg * sc[0] * s.cosPhi - s.vLx;
        s.usy = s.vg * sc[0] * s.sinPhi - s.vLy;
        s.usz = s.vg * sc[1] - s.vLz;
        s.vs = Math.sqrt(s.usx * s.usx + s.usy * s.usy + s.usz * s.usz);
        s.wheel = wheelFor(s, s.vs);
    }

    /** The taken candidate's 1-sigma miss. */
    void fillSigmas(PieceSolve s) {
        ShotMath.sinCos(s.descent, sc);
        unc.budget(in, s.piece, tauS, s.tof, s.rangeM, s.cosPhi, s.sinPhi, sc[0], sc[1], s.vg, s.dzdv, s.dzdth, s.vLx,
                s.vLy, cameraAim, extraAz, extraRange, s.lob(), budget);
        s.sigLat = budget.sigmaLatM;
        s.sigVert = budget.sigmaVertM;
    }
}
