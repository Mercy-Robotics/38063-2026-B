package org.firstinspires.ftc.teamcode.shot;

import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.math.NormalCdf;

/**
 * Turns marked practice shots into the exit speed ratio and the launch angle offset. Each mark says only where the ball
 * went, so every ratio and angle is weighed by how well it explains all the marks so far. A wrong press is expected now
 * and then, and no single mark decides. <p> A piece is learned once its ratio is no longer the shipped guess. Until both
 * are, each piece is fitted alone. After that a change is wheel wear: both pieces share it, and the angles stay. <p> One
 * session moves a ratio no further than {@link #SPAN_REL}, or {@link #WEAR_SPAN_REL} for wear.
 */
public final class ShotPractice {
    /** {@code HIGH}: hit the top edge and dropped in front, which looks short but is too fast. */
    public enum Mark { SHORT, GOOD, LONG, HIGH }

    /** Practice shots per piece. */
    public static final int SHOTS_PER_PIECE = 30;
    /** A new value is used after this many marks. */
    public static final int GROUP = 5;
    /** Good shots do not say how far off the middle they are, so some groups shoot fast or slow on purpose. */
    private static final double[] TEST_SPEED_REL = {0.0, 0.04, -0.06, 0.04, -0.06, 0.0};
    /** The most one session may change the ratio. */
    public static final double SPAN_REL = 0.20;
    public static final double WEAR_SPAN_REL = 0.15;
    /** Turret axis to CELL (m): the best place to practice, for every other distance too. */
    public static final double RANGE_M = 1.5;
    private static final int RATIOS = 81;
    private static final int ANGLES = 13;
    public static final double ANGLE_SPAN_RAD = StrictMath.toRadians(3.0);
    /** How far off the ratio is expected to be, as a share of the span. */
    private static final double RATIO_SD = 0.5; // est
    private static final double ANGLE_SD_RAD = StrictMath.toRadians(1.5); // est
    /** The real spread over the predicted one: unknown until stage 3. */
    private static final double[] SPREADS = {1.0, 2.0, 3.0};
    /** The share of presses that may be wrong. */
    private static final double WRONG_PRESS = 0.15; // est
    private static final int MARKS = Mark.values().length;

    /** One fired shot, as the solver saw it. */
    public static final class Shot {
        public int piece;
        /** In use when it was fired. */
        public double eta0;
        public double dalphaRad;
        /** Height change at the opening per 1.0 of relative speed, and per rad (m). */
        public double vertPerVRel;
        public double vertPerRad;
        /** Room above and below the predicted crossing, less the ball radius (m). */
        public double roomUpM;
        public double roomDownM;
        public double sigmaVertM;
        public double ballDiameterM;

        /** The solver's answer for the ball about to be fired. */
        public void read(ShotParams p, ShotSolution sol, MovingShotSolver solver) {
            piece = BallSpec.pieceIndex(sol.piece);
            if (piece < 0) {
                return;
            }
            eta0 = p.eta0(piece);
            dalphaRad = p.dalphaRad(piece);
            vertPerVRel = solver.vertPerVRel();
            vertPerRad = solver.vertPerRad();
            roomUpM = sol.mVertPlus;
            roomDownM = sol.mVertMinus;
            sigmaVertM = sol.sigmaVert;
            ballDiameterM = piece == ShotParams.NECTAR ? FieldConfig.PIECE_NECTAR_DIAMETER_M
                    : FieldConfig.PIECE_POLLEN_DIAMETER_M;
        }

        boolean usable() {
            return (piece == ShotParams.POLLEN || piece == ShotParams.NECTAR) && eta0 > 0.0
                    && Math.abs(vertPerVRel) > 1e-6 && Double.isFinite(vertPerVRel + vertPerRad + roomUpM + roomDownM)
                    && sigmaVertM > 0.0 && Double.isFinite(sigmaVertM);
        }
    }

    private final double[][][][] logP = new double[2][SPREADS.length][RATIOS][ANGLES];
    private final double[] base = new double[2];
    private final double[] baseAlpha = new double[2];
    private final double[] eta = new double[2];
    private final double[] alpha = new double[2];
    private final int[] marks = new int[2];
    private final double[] left = new double[2];
    /** The ratios this code shipped with. Never edit them: any other value counts as learned. */
    private static final double[] GUESS = {0.758, 0.730};
    private boolean shared;
    private boolean open;

    /** Goes on with the session that {@link #stop} left, or starts one when it was finished or the values were edited. */
    public void start(ShotParams p) {
        if (!open || p.eta0(0) != left[0] || p.eta0(1) != left[1]) {
            begin(p);
        }
    }

    /** Ends an OpMode: {@link #keptEta0} says what stays in use. */
    public void stop() {
        for (int pc = 0; pc < 2; pc++) {
            left[pc] = keptEta0(pc);
        }
        open = shotsLeft(0) > 0 || shotsLeft(1) > 0;
    }

    private static boolean learned(ShotParams p, int piece) {
        return p.eta0(piece) != GUESS[piece];
    }

    public void begin(ShotParams p) {
        shared = learned(p, ShotParams.POLLEN) && learned(p, ShotParams.NECTAR);
        open = true;
        for (int pc = 0; pc < 2; pc++) {
            base[pc] = p.eta0(pc);
            baseAlpha[pc] = p.dalphaRad(pc);
            eta[pc] = base[pc];
            alpha[pc] = baseAlpha[pc];
            marks[pc] = 0;
            for (int s = 0; s < SPREADS.length; s++) {
                for (int i = 0; i < RATIOS; i++) {
                    for (int j = 0; j < ANGLES; j++) {
                        double r = ratio(i) / (RATIO_SD * (shared ? WEAR_SPAN_REL : SPAN_REL));
                        double a = angle(j) / ANGLE_SD_RAD;
                        logP[pc][s][i][j] = -0.5 * (r * r + a * a);
                    }
                }
            }
        }
    }

    private double ratio(int i) {
        return (shared ? WEAR_SPAN_REL : SPAN_REL) * (2.0 * i / (RATIOS - 1) - 1.0);
    }

    private static double angle(int j) {
        return ANGLE_SPAN_RAD * (2.0 * j / (ANGLES - 1) - 1.0);
    }

    /** False when the shot tells nothing. */
    public boolean mark(Shot shot, Mark mark) {
        if (!shot.usable()) {
            return false;
        }
        int pc = shot.piece;
        double[][][] lp = logP[shared ? 0 : pc];
        double max = Double.NEGATIVE_INFINITY;
        for (int s = 0; s < SPREADS.length; s++) {
            double sd = SPREADS[s] * shot.sigmaVertM;
            for (int i = 0; i < RATIOS; i++) {
                double dv = base[pc] * (1.0 + ratio(i)) / shot.eta0 - 1.0;
                for (int j = 0; j < ANGLES; j++) {
                    double da = baseAlpha[pc] + (shared ? 0.0 : angle(j)) - shot.dalphaRad;
                    double h = shot.vertPerVRel * dv + shot.vertPerRad * da;
                    lp[s][i][j] += StrictMath.log((1.0 - WRONG_PRESS) * chance(mark, h, sd, shot) + WRONG_PRESS / MARKS);
                    max = Math.max(max, lp[s][i][j]);
                }
            }
        }
        double sum = 0.0;
        double r = 0.0;
        double a = 0.0;
        for (double[][] spread : lp) {
            for (int i = 0; i < RATIOS; i++) {
                for (int j = 0; j < ANGLES; j++) {
                    double w = StrictMath.exp(spread[i][j] - max);
                    sum += w;
                    r += w * ratio(i);
                    a += w * angle(j);
                }
            }
        }
        marks[pc]++;
        for (int q = 0; q < 2; q++) {
            if (shared || q == pc) {
                eta[q] = base[q] * (1.0 + r / sum);
                alpha[q] = baseAlpha[q] + (shared ? 0.0 : a / sum);
            }
        }
        return true;
    }

    /** The chance of a mark for a ball expected {@code h} above the predicted crossing. */
    private static double chance(Mark mark, double h, double sd, Shot s) {
        // a ball drops in while its center is inside the edge, and touches the edge up to a radius outside
        double radius = 0.5 * s.ballDiameterM;
        double low = NormalCdf.cdf((-s.roomDownM - radius - h) / sd);
        double in = NormalCdf.cdf((s.roomUpM + radius - h) / sd);
        double edge = NormalCdf.cdf((s.roomUpM + 2.0 * radius - h) / sd);
        switch (mark) {
            case SHORT:
                return low;
            case GOOD:
                return in - low;
            case HIGH:
                return edge - in;
            default:
                return 1.0 - edge;
        }
    }

    /** The value the marks point to. */
    public double eta0(int piece) {
        return eta[piece];
    }

    /** The speed error this group shoots with on purpose. */
    public double testSpeedRel(int piece) {
        int done = shared ? marks[0] + marks[1] : marks[piece];
        return TEST_SPEED_REL[Math.min(TEST_SPEED_REL.length - 1, done / GROUP)];
    }

    /** What the robot shoots with during practice. */
    public double aimEta0(int piece) {
        return eta[piece] / (1.0 + testSpeedRel(piece));
    }

    public double dalphaRad(int piece) {
        return alpha[piece];
    }

    /** What a match uses: the fitted value once the piece has all its shots, else the one from before the session. */
    public double keptEta0(int piece) {
        return shotsLeft(piece) == 0 ? eta[piece] : base[piece];
    }

    public double keptDalphaRad(int piece) {
        return shotsLeft(piece) == 0 ? alpha[piece] : baseAlpha[piece];
    }

    /** Both pieces were learned before, so every mark counts for both. */
    public boolean shared() {
        return shared;
    }

    public int shotsLeft(int piece) {
        int done = shared ? marks[0] + marks[1] : marks[piece];
        return Math.max(0, SHOTS_PER_PIECE - done);
    }
}
