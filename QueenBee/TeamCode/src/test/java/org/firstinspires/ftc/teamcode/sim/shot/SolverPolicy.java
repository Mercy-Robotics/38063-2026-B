package org.firstinspires.ftc.teamcode.sim.shot;

import org.firstinspires.ftc.teamcode.config.QbTuning;
import org.firstinspires.ftc.teamcode.core.Alerts;
import org.firstinspires.ftc.teamcode.core.ComputeWorker;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.game.HiveModel;
import org.firstinspires.ftc.teamcode.game.TagMap;
import org.firstinspires.ftc.teamcode.shot.FireMode;
import org.firstinspires.ftc.teamcode.shot.FireReason;
import org.firstinspires.ftc.teamcode.shot.FireReasons;
import org.firstinspires.ftc.teamcode.shot.KickerFeed;
import org.firstinspires.ftc.teamcode.shot.NoShotReason;
import org.firstinspires.ftc.teamcode.shot.ShotInputs;
import org.firstinspires.ftc.teamcode.shot.ShotParams;
import org.firstinspires.ftc.teamcode.shot.ShotRecord;
import org.firstinspires.ftc.teamcode.shot.ShotSolution;
import org.firstinspires.ftc.teamcode.shot.ShotStep;
import org.firstinspires.ftc.teamcode.shot.ShotTrim;
import org.firstinspires.ftc.teamcode.sim.SimShotSurfaces;

/**
 * The robot's shot code as a {@link ShotPolicy} (M4-PLAN.md 7 step 3, G17): the same {@link ShotStep} the robot runs at
 * step 8 ({@code MovingShotSolver} on the committed surfaces, its check, {@code ShotRules}, and {@code FireGate}), fed
 * the rig's noisy {@link ShotInputs} and only what {@link ShotRig.Known} says (never the rig's truth fields).
 * <ul>
 *   <li>The target is the policy's own: a {@link HiveModel} told our HIVE's tilt state ({@code Known.hiveTiltCode}),
 *       asked for our up CELL each loop, as the robot asks its localizer's HIVE model.</li>
 *   <li>The gate runs in AUTO_SCORE (the TeleOp default). The parameters are the committed ones with the calibration
 *       stage at C2: in the drawn and nominal worlds the robot's model values are the world's nominal values, which is
 *       what C2 certifies on the real robot (G2). Under the committed C0 the gate refuses {@code UNCALIBRATED} for every
 *       auto-fire mode, as it must.</li>
 *   <li>It fires on the gate's permit and tells the gate ({@code noteFired}, the volley hysteresis). The decision
 *       carries the solver's P(make), the first blocking reason, and run B's predicted crossing.</li>
 *   <li>It learns from each fired shot ({@code onResult}) the way the practice trims do (SHOT-PHYSICS.md 17.3,
 *       {@code ShotTrim.addRecord}): the seen offset of the crossing from run B's predicted crossing, on the opening's
 *       right and up axes, with run B's vertical sensitivity. The rig measures the crossing exactly; on the robot the
 *       offset comes from tracked video or a marked board. This is what follows the drawn world's efficiency drift
 *       (-1% per 20 shots, TEST-PLAN.md 6.4).</li>
 *   <li>When a trim passes half its bound ({@code ShotTrim.refitNeeded}, the "Refit the shot model" alert of
 *       SHOT-PHYSICS.md 17.5) it stands in for the team's refit: like {@code ShotFit} on the shots since the last refit,
 *       the piece's efficiency terms (eta0 to eta4 and spinEta, so the spin ratio and the surface stay) are scaled by
 *       the trim at the bin that tripped times the mean speed residual left over those shots (up to
 *       {@link #REFIT_WINDOW}), and that piece's trims are re-seeded around it. V3's "trims plus refit" calibration is the same step. Without it a 200-shot set in the
 *       drawn world drifts past the 3% trim bound by design (-10% eta by shot 200) and the grid fails on LOW
 *       misses.</li>
 * </ul>
 */
public final class SolverPolicy implements ShotPolicy {
    private final ShotStep step;
    private final HiveModel hive = new HiveModel();
    private final ShotSolution sol = new ShotSolution();
    private final FireReasons fire = new FireReasons();
    private Alliance alliance = Alliance.RED;
    /** The shot in flight: its inputs and solution at the fire loop, run B's sensitivity, and the opening's axes. */
    private final ShotRecord pending = new ShotRecord();
    private boolean pendingValid;
    private double pendingVertPerV;
    private double pendingRangeM;
    private boolean pendingRaised;
    private double rightX;
    private double rightY;
    private double upX;
    private double upY;
    private double upZ;
    /** Shots per piece the stand-in refit averages (the last ones since the previous refit). */
    public static final int REFIT_WINDOW = 20;
    /**
     * Shots of a piece since its last refit before another may run: a team refits after a batch of shots, never after
     * every shot. Without it a second bin still over half its bound tripped a refit on every shot, each folding a
     * one-shot residual, and the etas ran away (the nightly still grid lost every NECTAR shot to it).
     */
    public static final int REFIT_MIN_SHOTS = 10;
    private final double[][] resid = new double[2][REFIT_WINDOW];
    private final int[] residN = new int[2];
    /** Trim updates taken, and refits stood in for (tests and reports). */
    public int learned;
    public int refits;
    private final ShotParams p;

    /** The rig is not read (only {@link ShotRig.Known} and the inputs are); the constructor form is the rig's. */
    public SolverPolicy(ShotRig rig) {
        p = ShotParams.defaults();
        p.calStage = QbTuning.Shot.STAGE_C2;
        step = new ShotStep(p, null, new Alerts(), ComputeWorker.inline(() -> 0L), false, null,
                SimShotSurfaces.COMMITTED);
        hive.setShotParams(p);
    }

    /** The shot step (tests read its solver and gate). */
    public ShotStep step() {
        return step;
    }

    @Override
    public String name() {
        return "solver";
    }

    @Override
    public void reset(ShotRig.Known known) {
        step.resetOpMode();
        alliance = known.alliance == 1 ? Alliance.BLUE : Alliance.RED;
        hive.reset();
        int h = alliance == Alliance.BLUE ? TagMap.HIVE_BLUE : TagMap.HIVE_RED;
        hive.assume(h, known.hiveTiltCode == HiveModel.FIT_AUD_UP);
    }

    @Override
    public void decide(ShotRig.Known known, ShotInputs in, Decision out) {
        ShotInputs mine = step.inputs();
        mine.copyFrom(in);
        hive.target(alliance, (long) (known.tNowS * 1e9), mine.target);
        in.target.copyFrom(mine.target);
        step.solveAndGate(alliance, FireMode.AUTO_SCORE, 0.0, sol, fire);
        out.feasible = sol.feasible;
        if (sol.feasible || sol.turretRad != 0.0) {
            // As M5's AimMachine must: the solver's turret is the angle needed AT RELEASE, so the turret is led by the
            // feedforward rate over tau and reaches it at release (the gate and run B push the turret forward by tau)
            double tau = sol.releaseTimeS - mine.tNowS;
            out.turretRad = sol.feasible && tau > 0.0 ? sol.turretRad - sol.turretRateRadPerS * tau : sol.turretRad;
            out.turretRateRadPerS = sol.turretRateRadPerS;
        }
        if (sol.feasible) {
            out.hoodRad = sol.hoodRad;
            out.wheelRadPerS = sol.wheelRadPerS;
            out.predX = sol.crossX;
            out.predY = sol.crossY;
            out.predZ = sol.crossZ;
        }
        out.pMake = sol.feasible ? sol.pMake : Double.NaN;
        out.fire = fire.permit;
        if (fire.permit) {
            step.gate().noteFired(mine.tNowS, mine.target, mine.piece);
            pending.capture(mine, sol);
            pendingValid = true;
            pendingVertPerV = step.solver().vertPerVRel;
            pendingRangeM = step.solver().verifyRangeM;
            pendingRaised = KickerFeed.raised(mine.liftM);
            // right of the shot as the shooter sees it: the shot runs against the opening's outward normal
            double nx = mine.target.normal.x;
            double ny = mine.target.normal.y;
            double h = Math.hypot(nx, ny);
            rightX = h > 1e-9 ? -ny / h : 0.0;
            rightY = h > 1e-9 ? nx / h : 0.0;
            upX = mine.target.heightAxis.x;
            upY = mine.target.heightAxis.y;
            upZ = mine.target.heightAxis.z;
        } else {
            FireReason r = fire.first();
            out.reasonCode = r == null ? -1 : r.code;
            // NO_SOLUTION names the solver's first reason too (the reports' outcome table)
            out.reasonName = r == null ? "" : r == FireReason.NO_SOLUTION
                    ? r.name() + "/" + NoShotReason.name(NoShotReason.first(sol.noShotBits)) : r.name();
        }
    }

    @Override
    public void onResult(ShotRig.ShotRecord rec) {
        if (!pendingValid || !rec.fired || !rec.crossed) {
            pendingValid = false;
            return;
        }
        pendingValid = false;
        double dx = rec.crossX - pending.solution.crossX;
        double dy = rec.crossY - pending.solution.crossY;
        double dz = rec.crossZ - pending.solution.crossZ;
        pending.seenLatM = dx * rightX + dy * rightY;
        pending.seenVertM = dx * upX + dy * upY + dz * upZ;
        pending.mark(rec.made ? ShotRecord.RESULT_MADE : ShotRecord.RESULT_MISS, 0);
        ShotTrim trim = step.trim();
        if (trim.addRecord(pending, pendingRangeM, pendingRaised, pendingVertPerV)) {
            learned++;
            int pc = trim.lastPiece;
            resid[pc][residN[pc] % REFIT_WINDOW] = pending.seenVertM / pendingVertPerV;
            residN[pc]++;
            if (trim.refitNeeded && residN[pc] >= REFIT_MIN_SHOTS) {
                int n = Math.min(residN[pc], REFIT_WINDOW);
                double mean = 0.0;
                for (int i = 0; i < n; i++) {
                    mean += resid[pc][i];
                }
                mean = n > 0 ? mean / n : 0.0;
                double t = trim.trimV(pc, trim.lastRaised, pendingRangeM);
                refit(trim, pc, (1.0 + t) * (1.0 + mean) - 1.0, t);
                residN[pc] = 0;
            }
        }
    }

    /** The stand-in refit: fold {@code m} into the piece's efficiency, keep every other trim (see the class comment). */
    private void refit(ShotTrim trim, int piece, double m, double tripped) {
        double k = 1.0 + m;
        if (piece == ShotParams.NECTAR) {
            p.eta0Nectar *= k;
            p.eta1Nectar *= k;
            p.eta2Nectar *= k;
            p.eta3Nectar *= k;
            p.eta4Nectar *= k;
            p.spinEtaNectar *= k;
        } else {
            p.eta0Pollen *= k;
            p.eta1Pollen *= k;
            p.eta2Pollen *= k;
            p.eta3Pollen *= k;
            p.eta4Pollen *= k;
            p.spinEtaPollen *= k;
        }
        for (int pc = 0; pc < 2; pc++) {
            for (int r = 0; r < 2; r++) {
                double[] sv = p.trimV(pc, r == 1);
                double[] sp = p.trimPsiRad(pc, r == 1);
                for (int b = 0; b < ShotTrim.BINS; b++) {
                    double range = QbTuning.Shot.TRIM_BIN_START_M + (b + 0.5) * QbTuning.Shot.TRIM_BIN_WIDTH_M;
                    double t = trim.trimV(pc, r == 1, range);
                    sv[b] = pc == piece ? (1.0 + t) / (1.0 + tripped) - 1.0 : t;
                    sp[b] = trim.trimPsi(pc, r == 1, range);
                }
            }
        }
        trim.seed();
        refits++;
    }
}
