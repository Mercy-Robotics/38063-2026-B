package org.firstinspires.ftc.teamcode.teleop;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.config.Bindings;
import org.firstinspires.ftc.teamcode.config.MatchLock;
import org.firstinspires.ftc.teamcode.config.TuningShadow;
import org.firstinspires.ftc.teamcode.localization.GyroGuard;
import org.firstinspires.ftc.teamcode.shot.BallSpec;
import org.firstinspires.ftc.teamcode.shot.MovingShotSolver;
import org.firstinspires.ftc.teamcode.shot.ShotParams;
import org.firstinspires.ftc.teamcode.shot.ShotPractice;
import org.firstinspires.ftc.teamcode.shot.ShotPractice.Mark;

/**
 * QB Shot Practice: one ball, one mark. Fire holds after every ball until the driver marks or skips it, so a mark cannot
 * land on another shot. Every {@link ShotPractice#GROUP} marks the fitted value goes live with a rumble and a line on the screen.
 * A piece stopped before its last shot gets its old value back.
 */
public final class PracticeMarks {
    private static final String[] NAMES = {"POLLEN", "NECTAR"};
    private static final int NONE = -1;

    private ShotPractice fit = new ShotPractice();
    /** The newest solution per piece: the solver may already be on the next ball when one is counted. */
    private final ShotPractice.Shot[] aimed = {new ShotPractice.Shot(), new ShotPractice.Shot()};
    private int waiting = NONE;
    private boolean twoFired;
    private boolean started;
    private double rangeM = Double.NaN;
    private final int[] sinceUse = new int[2];
    private final double[] before = new double[2];

    /** The session goes on over OpMode restarts: a TeleOp ends after 2 minutes. */
    public void resume(ShotPractice session) {
        fit = session;
    }

    public void reset() {
        waiting = NONE;
        twoFired = false;
        started = false;
        sinceUse[0] = 0;
        sinceUse[1] = 0;
    }

    /** A fired ball has no mark yet: hold fire. */
    public boolean waiting() {
        return waiting != NONE;
    }

    /** Step 7. */
    public void read(Bindings.Reader r, Feedback feedback, double tS) {
        if (!started || waiting == NONE) {
            return;
        }
        Mark m = r.pressed(Bindings.Job.MARK_SHORT) ? Mark.SHORT
                : r.pressed(Bindings.Job.MARK_GOOD) ? Mark.GOOD
                : r.pressed(Bindings.Job.MARK_LONG) ? Mark.LONG
                : r.pressed(Bindings.Job.MARK_TOP_EDGE) ? Mark.HIGH : null;
        boolean skip = r.pressed(Bindings.Job.MARK_SKIP);
        if (m == null && !skip) {
            return;
        }
        int pc = waiting;
        boolean usable = m != null && !twoFired && fit.mark(aimed[pc], m);
        waiting = NONE;
        twoFired = false;
        if (!usable) {
            feedback.cue(Feedback.Cue.REFUSED, Feedback.BOTH, tS);
            return;
        }
        sinceUse[pc]++;
        if (sinceUse[pc] >= ShotPractice.GROUP || fit.shotsLeft(pc) == 0) {
            use();
            feedback.cue(Feedback.Cue.DONE, Feedback.BOTH, tS);
        } else {
            feedback.cue(Feedback.Cue.PICK, Feedback.BOTH, tS);
        }
    }

    private void use() {
        for (int pc = 0; pc < 2; pc++) {
            put(pc, fit.aimEta0(pc), fit.dalphaRad(pc));
            sinceUse[pc] = 0;
        }
    }

    private void put(int pc, double eta0, double dalphaRad) {
        TuningShadow.setShotFit(pc == ShotParams.NECTAR, eta0, Math.toDegrees(dalphaRad));
    }

    /** After step 9, while the match phase is RUNNING. */
    public void watch(RobotState s, ShotParams p, MovingShotSolver solver) {
        if (MatchLock.MATCH_LOCK) {
            return; // no value changes at an event
        }
        if (!started) {
            started = true;
            fit.start(p);
            before[0] = p.eta0(0);
            before[1] = p.eta0(1);
            use();
        }
        int aim = BallSpec.pieceIndex(s.shot.piece);
        if (waiting == NONE && aim >= 0 && s.shot.feasible) {
            aimed[aim].read(p, s.shot, solver);
            rangeM = solver.verifyRangeM();
        }
        if (s.sup.ballFired) {
            twoFired = waiting != NONE;
            waiting = Math.max(0, BallSpec.pieceIndex(s.sup.firedPiece));
            twoFired |= BallSpec.pieceIndex(s.sup.firedPiece) < 0;
        }
    }

    public void stop() {
        if (!started) {
            return;
        }
        started = false;
        fit.stop();
        for (int pc = 0; pc < 2; pc++) {
            put(pc, fit.keptEta0(pc), fit.keptDalphaRad(pc));
        }
    }

    /** One screen line. */
    public void line(StringBuilder sb) {
        if (MatchLock.MATCH_LOCK) {
            sb.append("MATCH_LOCK is on: practice is off");
            return;
        }
        if (waiting != NONE) {
            sb.append(twoFired ? "SKIP IT (LT): which ball?  " : "MARK THE ").append(twoFired ? "" : NAMES[waiting]).append("  ");
        }
        sb.append("range ");
        GyroGuard.appendFixed(sb, rangeM, 2);
        sb.append(" m, want ").append(ShotPractice.RANGE_M).append("  ");
        for (int pc = 0; pc < 2; pc++) {
            sb.append(NAMES[pc]).append(' ');
            GyroGuard.appendFixed(sb, before[pc], 3);
            sb.append(" > ");
            GyroGuard.appendFixed(sb, fit.eta0(pc), 3);
            sb.append(", ").append(fit.shotsLeft(pc)).append(" left");
            double test = fit.testSpeedRel(pc);
            sb.append(test > 0.0 ? ", fast on purpose  " : test < 0.0 ? ", slow on purpose  " : "  ");
        }
    }
}
