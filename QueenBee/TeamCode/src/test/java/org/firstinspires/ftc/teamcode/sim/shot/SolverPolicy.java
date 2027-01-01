package org.firstinspires.ftc.teamcode.sim.shot;

import org.firstinspires.ftc.teamcode.core.Alerts;
import org.firstinspires.ftc.teamcode.core.ComputeWorker;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.game.BallType;
import org.firstinspires.ftc.teamcode.game.HiveModel;
import org.firstinspires.ftc.teamcode.game.TagMap;
import org.firstinspires.ftc.teamcode.shot.FireMode;
import org.firstinspires.ftc.teamcode.shot.FireReason;
import org.firstinspires.ftc.teamcode.shot.FireReasons;
import org.firstinspires.ftc.teamcode.shot.KickerFeed;
import org.firstinspires.ftc.teamcode.shot.NoShotReason;
import org.firstinspires.ftc.teamcode.shot.ShotInputs;
import org.firstinspires.ftc.teamcode.shot.ShotParams;
import org.firstinspires.ftc.teamcode.shot.ShotPractice;
import org.firstinspires.ftc.teamcode.shot.ShotRecord;
import org.firstinspires.ftc.teamcode.shot.ShotSolution;
import org.firstinspires.ftc.teamcode.shot.ShotStep;
import org.firstinspires.ftc.teamcode.shot.ShotTrim;
import org.firstinspires.ftc.teamcode.sim.SimShotSurfaces;

/**
 * The robot's own {@link ShotStep}, fed the rig's noisy inputs and only what {@link ShotRig.Known} says. The gate runs
 * in AUTO_SCORE at calibration stage C2. <p> It learns from each fired shot as the practice trims do. When a trim
 * passes half its bound it stands in for the team's refit: the piece's efficiency terms are scaled by that trim times
 * the median residual left, and the trims are re-seeded. Without it the drawn world's efficiency drift passes the trim
 * bound within 200 shots. <p> When a shot needs more speed than the motor has and the learned efficiency is
 * under {@link #WORN_ETA_SHARE}, the team fits new wheels and goes
 * back to the shipped efficiency.
 */
public final class SolverPolicy implements ShotPolicy {
    private final ShotStep step;
    private final HiveModel hive = new HiveModel();
    private final ShotSolution sol = new ShotSolution();
    private final FireReasons fire = new FireReasons();
    private Alliance alliance = Alliance.RED;
    /** The shot in flight: its solution, sensitivity, and the opening's axes. */
    private final ShotRecord pending = new ShotRecord();
    private boolean pendingValid;
    private double pendingVertPerV;
    private double pendingRangeM;
    private boolean pendingRaised;
    private double predX;
    private double predY;
    private double predZ;
    private double rightX;
    private double rightY;
    private double upX;
    private double upY;
    private double upZ;
    /** Shots per piece the refit averages. */
    public static final int REFIT_WINDOW = 20;
    /**
     * Shots of a piece between refits. Without it a second bin over half its bound refits on every shot, each folding
     * in a one-shot residual, and the etas run away.
     */
    public static final int REFIT_MIN_SHOTS = 10;
    private final double[][] resid = new double[2][REFIT_WINDOW];
    private final int[] residN = new int[2];
    /** False in a match: the trims stay as practice left them. */
    public boolean learn = true;
    /** The first fit on new wheels: each piece has its own ratio. Later changes are wear, which both share. */
    public boolean calibrating;
    /** The QB Shot Practice OpMode's own fit from the driver's marks; replaces the trims. */
    public ShotPractice practice;
    /** This share of the marks is a wrong button. */
    public double wrongPress;
    /** The driver takes the new values after this many marks. */
    private static final int TAKE_EVERY = ShotPractice.GROUP;
    private int marked;
    private final ShotPractice.Shot practiceShot = new ShotPractice.Shot();
    private final ShotTruthWorld.Rng presses;
    public int learned;
    public int refits;
    private final ShotParams p;
    private final ShotRig rig;
    private boolean wheelsSpent;
    /** The last attempt needed more wheel speed than there is. */
    public boolean wheelLimited;
    public int wheelSets = 1;
    /** Shots of each set the team has taken off. */
    public final java.util.List<Integer> shotsPerSet = new java.util.ArrayList<>();
    /** Wheels are worn below this share of their shipped efficiency (runbook). */
    public static final double WORN_ETA_SHARE = 0.75;

    /** Exactly the shipped values. */
    public SolverPolicy(ShotRig rig) {
        this(rig, false);
    }

    /** {@code measured}: the spread allowances as the runbook's stage 3 would find them in this world. */
    public SolverPolicy(ShotRig rig, boolean measured) {
        this.rig = rig;
        p = ShotParams.defaults();
        p.calStage = ShotParams.STAGE_C2;
        if (measured) {
            // the observer's error is in wheelVarRel, and the crossings spread no wider than the other terms say
            p.sigmaWheelRel = 0.0;
            p.sigmaModelLatM = 0.0;
            p.sigmaModelVertM = 0.0;
        }
        presses = new ShotTruthWorld.Rng(rig.world.seed * 17L + 3L);
        step = new ShotStep(p, null, new Alerts(), ComputeWorker.inline(() -> 0L), false, null,
                SimShotSurfaces.COMMITTED);
        hive.setShotParams(p);
    }

    public ShotStep step() {
        return step;
    }

    @Override
    public ShotInputs inputs() {
        return step.inputs();
    }

    @Override
    public String name() {
        return "solver";
    }

    @Override
    public void reset(ShotRig.Known known) {
        if (wheelsSpent) {
            newWheels();
        }
        step.resetOpMode();
        alliance = known.alliance == 1 ? Alliance.BLUE : Alliance.RED;
        hive.reset();
        int h = alliance == Alliance.BLUE ? TagMap.HIVE_BLUE : TagMap.HIVE_RED;
        hive.assume(h, known.hiveTiltCode == HiveModel.FIT_AUD_UP);
    }

    @Override
    public void decide(ShotRig.Known known, ShotInputs in, Decision out) {
        hive.target(alliance, (long) (known.tNowS * 1e9), in.target);
        step.solver().setFeedWindow(known.feeding);
        step.solveAndGate(alliance, FireMode.AUTO_SCORE, 0.0, sol, fire);
        out.feasible = sol.feasible;
        if (sol.feasible || sol.turretRad != 0.0) {
            // the solver's turret is the angle needed at release, so lead it by the feedforward over tau
            double tau = sol.releaseTimeS - in.tNowS;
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
        if (known.feeding) {
            return;
        }
        int pc = known.piece == BallType.POLLEN ? ShotParams.POLLEN : ShotParams.NECTAR;
        wheelLimited = !sol.feasible && (sol.noShotBits & NoShotReason.WHEEL_LIMIT) != 0;
        wheelsSpent = wheelLimited && p.eta0(pc) < WORN_ETA_SHARE * ShotParams.defaults().eta0(pc);
        out.fire = fire.permit;
        if (fire.permit) {
            step.gate().noteFired(in.tNowS, in.target, in.piece);
            pending.solution.piece = sol.piece;
            pending.solution.sigmaLat = sol.sigmaLat;
            pending.solution.sigmaVert = sol.sigmaVert;
            predX = sol.crossX;
            predY = sol.crossY;
            predZ = sol.crossZ;
            pendingValid = true;
            practiceShot.read(p, sol, step.solver());
            pendingVertPerV = step.solver().vertPerVRel();
            pendingRangeM = step.solver().verifyRangeM();
            pendingRaised = KickerFeed.raised(in.liftM);
            // right of the shot as the shooter sees it
            double nx = in.target.normal.x;
            double ny = in.target.normal.y;
            double h = Math.hypot(nx, ny);
            rightX = h > 1e-9 ? -ny / h : 0.0;
            rightY = h > 1e-9 ? nx / h : 0.0;
            upX = in.target.heightAxis.x;
            upY = in.target.heightAxis.y;
            upZ = in.target.heightAxis.z;
        } else {
            FireReason r = fire.first();
            out.reasonCode = r == null ? -1 : r.code;
            // NO_SOLUTION names the solver's first reason too
            out.reasonName = r == null ? "" : r == FireReason.NO_SOLUTION
                    ? r.name() + "/" + NoShotReason.name(NoShotReason.first(sol.noShotBits)) : r.name();
        }
    }

    @Override
    public void onResult(ShotRig.ShotRecord rec) {
        if (!learn || !pendingValid || !rec.fired || !rec.headed) {
            pendingValid = false;
            return;
        }
        pendingValid = false;
        if (practice != null) {
            press(rec);
            return;
        }
        double dx = rec.headX - predX;
        double dy = rec.headY - predY;
        double dz = rec.headZ - predZ;
        pending.seenLatM = dx * rightX + dy * rightY;
        pending.seenVertM = dx * upX + dy * upY + dz * upZ;
        pending.result = rec.made ? ShotRecord.RESULT_MADE : ShotRecord.RESULT_MISS;
        ShotTrim trim = step.trim();
        if (trim.addRecord(pending, pendingRangeM, pendingRaised, pendingVertPerV)) {
            learned++;
            int pc = trim.lastPiece;
            resid[pc][residN[pc] % REFIT_WINDOW] = pending.seenVertM / pendingVertPerV;
            residN[pc]++;
            if (trim.refitNeeded && residN[pc] >= REFIT_MIN_SHOTS) {
                int n = Math.min(residN[pc], REFIT_WINDOW);
                // the median: one ball off a rim must not move the fit
                double[] sorted = java.util.Arrays.copyOf(resid[pc], n);
                java.util.Arrays.sort(sorted);
                double mid = n > 0 ? 0.5 * (sorted[(n - 1) / 2] + sorted[n / 2]) : 0.0;
                double t = trim.trimV(pc, trim.lastRaised, pendingRangeM);
                double m = (1.0 + t) * (1.0 + mid) - 1.0;
                refit(trim, pc, m, t);
                if (!calibrating) {
                    refit(trim, 1 - pc, m, 0.0); // wear: both pieces use the same wheel
                    residN[1 - pc] = 0;
                }
                residN[pc] = 0;
            }
        }
    }

    /** Starts the OpMode's practice from the values in use. */
    public void startPractice() {
        practice = new ShotPractice();
        practice.start(p);
    }

    private void press(ShotRig.ShotRecord rec) {
        ShotPractice.Mark mark = seen(rec);
        if (mark == null) {
            return; // wide: the driver skips it
        }
        if (presses.uniform() < wrongPress) {
            ShotPractice.Mark[] all = ShotPractice.Mark.values();
            mark = all[(mark.ordinal() + 1 + (int) (presses.uniform() * (all.length - 1))) % all.length];
        }
        practice.mark(practiceShot, mark);
        if (++marked % TAKE_EVERY == 0) {
            takePractice();
        }
    }

    public int practiceLeft(int piece) {
        return practice.shotsLeft(piece);
    }

    public void endPractice() {
        p.eta0Pollen = practice.keptEta0(ShotParams.POLLEN);
        p.eta0Nectar = practice.keptEta0(ShotParams.NECTAR);
        p.dalphaPollenRad = practice.keptDalphaRad(ShotParams.POLLEN);
        p.dalphaNectarRad = practice.keptDalphaRad(ShotParams.NECTAR);
    }

    private void takePractice() {
        p.eta0Pollen = practice.aimEta0(ShotParams.POLLEN);
        p.eta0Nectar = practice.aimEta0(ShotParams.NECTAR);
        p.dalphaPollenRad = practice.dalphaRad(ShotParams.POLLEN);
        p.dalphaNectarRad = practice.dalphaRad(ShotParams.NECTAR);
    }

    /** What a person beside the field sees; null for a ball that only missed to the side. */
    static ShotPractice.Mark seen(ShotRig.ShotRecord rec) {
        if (rec.made || rec.outcome == CellContact.Outcome.BOUNCED_OUT) {
            return ShotPractice.Mark.GOOD;
        }
        if (rec.outcome == CellContact.Outcome.LEFT || rec.outcome == CellContact.Outcome.RIGHT) {
            return null;
        }
        if (!rec.headed || rec.headZ < rec.predZ) {
            return ShotPractice.Mark.SHORT;
        }
        return rec.outcome == CellContact.Outcome.HIGH ? ShotPractice.Mark.LONG : ShotPractice.Mark.HIGH;
    }

    private void newWheels() {
        wheelsSpent = false;
        wheelSets++;
        shotsPerSet.add(rig.world.shots);
        rig.world.shots = 0;
        ShotParams fresh = ShotParams.defaults();
        refit(step.trim(), ShotParams.POLLEN, fresh.eta0Pollen / p.eta0Pollen - 1.0, 0.0);
        refit(step.trim(), ShotParams.NECTAR, fresh.eta0Nectar / p.eta0Nectar - 1.0, 0.0);
        residN[ShotParams.POLLEN] = 0;
        residN[ShotParams.NECTAR] = 0;
    }

    /** Folds {@code m} into the piece's efficiency and keeps every other trim. */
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
                    double range = ShotTrim.BIN_START_M + (b + 0.5) * ShotTrim.BIN_WIDTH_M;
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
