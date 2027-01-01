package org.firstinspires.ftc.teamcode.shot;

/** One piece's solve: the release state of its last pass and the chosen candidate. SI, frame F. */
final class PieceSolve {
    int slot;
    int piece;
    ShotSurface surface;
    boolean raised;
    double feedMps;

    boolean feasible;
    int bits;
    boolean converged;
    int passes;

    /** The release point, the launcher's velocity there, and the vector to the aim point. */
    double px;
    double py;
    double pz;
    double vLx;
    double vLy;
    double vLz;
    double dx;
    double dy;
    double dz;
    double rangeM;
    double cosPhi;
    double sinPhi;

    /** The chosen candidate; {@code us*} is the ball's velocity relative to the launcher. */
    double thetaG;
    double score;
    double vs;
    double usx;
    double usy;
    double usz;
    double vg;
    double tof;
    double descent;
    double arrive;
    double dzdv;
    double dzdth;
    double wheel;
    double psiC;
    double hood;
    double sigLat;
    double sigVert;
    /** The ball's room above and below its aim point (m). */
    double mVertPlus;
    double mVertMinus;
    /** The best warm candidate was at the end of the span. */
    boolean edge;

    void begin(int slot, int piece, ShotSurface surface, boolean raised, double feedMps) {
        this.slot = slot;
        this.piece = piece;
        this.surface = surface;
        this.raised = raised;
        this.feedMps = feedMps;
        clear();
    }

    /** The release state and most candidate values stay from the last solve. */
    void clear() {
        feasible = false;
        bits = 0;
        converged = false;
        passes = 0;
        thetaG = 0.0;
        score = Double.NEGATIVE_INFINITY;
        wheel = 0.0;
        psiC = 0.0;
        hood = 0.0;
        edge = false;
    }

    boolean lob() {
        return slot == MovingShotSolver.SLOT_LOB;
    }

    /** The vertical change at the target per unit relative exit speed (m). */
    double vertPerVRel(double[] scratch) {
        ShotMath.sinCos(descent, scratch);
        return dzdv * scratch[0] * vg;
    }

    /** The same per rad of launch angle (m). */
    double vertPerRad(double[] scratch) {
        ShotMath.sinCos(descent, scratch);
        return dzdth * scratch[0];
    }
}
