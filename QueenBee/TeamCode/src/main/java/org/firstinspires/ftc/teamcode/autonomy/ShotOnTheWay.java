package org.firstinspires.ftc.teamcode.autonomy;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.nav.DriveGoal;
import org.firstinspires.ftc.teamcode.shot.FireMode;
import org.firstinspires.ftc.teamcode.superstructure.Goal;
import org.firstinspires.ftc.teamcode.superstructure.Requests;

/**
 * Shots while a drive goes on: with balls aboard and a good shot from the moving robot, fire is asked and the speed held
 * down so the fire gate's motion limits pass. The gate still decides every ball.
 */
public final class ShotOnTheWay {
    /** -Dqb.roll=false drives at full speed and stops to shoot, for comparison. */
    static final boolean ON = !"false".equals(System.getProperty("qb.roll"));
    /** -Dqb.next=false: a shot drive stops at its first good shot instead of rolling toward the next pickup. */
    static final boolean NEXT = ON && !"false".equals(System.getProperty("qb.next"));
    static final double MIN_P = 0.75;
    /** Fraction of full speed: 0.68 m/s, under the gate's 0.80 with room for noise. */
    static final double CAP = 0.4;

    private ShotOnTheWay() {
    }

    /** The shot from here, moving as it is, is good. */
    static boolean good(RobotState s, int held) {
        return ON && held > 0 && s.shot.feasible && s.shot.pMake >= MIN_P;
    }

    /** For a drive that does not ask for fire itself: a pickup or the park, far from its end. */
    static void apply(RobotState s, int held, Requests req, DriveGoal goal) {
        if (!good(s, held)) {
            return;
        }
        req.fireAsked = true;
        req.fireMode = FireMode.AUTO_SCORE;
        req.ask(Goal.SCORE, Requests.Source.ASSIST);
        goal.speedCap = Math.min(goal.speedCap, CAP);
    }
}
