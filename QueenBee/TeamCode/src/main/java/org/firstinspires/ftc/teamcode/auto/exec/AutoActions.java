package org.firstinspires.ftc.teamcode.auto.exec;

import org.firstinspires.ftc.teamcode.auto.routes.IntakeSource;
import org.firstinspires.ftc.teamcode.core.PortedFrom;
import org.firstinspires.ftc.teamcode.math.Pose2;

/**
 * What the route runner asks of the robot. The skeleton robot ({@code robot.QueenBee}, deleted in M0, readable at dbced1d) implemented it; tests use a fake.
 * Every call is non-blocking: set a request, then poll its "done" check on later loops.
 */
@PortedFrom(value = "skeleton:logic/auto/AutoActions.java", retireIn = "M6")
public interface AutoActions {
    /** Current field pose (in, rad), Pedro frame. */
    Pose2 pose();

    /** Drive toward a pose at most this power (placeholder controller until Pedro is tuned). */
    void driveTo(Pose2 target, double maxPower);

    boolean driveArrived();

    void stopDrive();

    /** Intake on or off (a routine: visor opens only for its own-ball spot, G408 still guarded). */
    void setIntake(IntakeSource source, boolean on);

    /** Run the FLOWER tool (true while the step runs; false = release, it stows). */
    void setFlowerRun(boolean run, Pose2 seat);

    /** True once the FLOWER tool is back on its stow stop. */
    boolean flowerStowed();

    /** Hold fire (one-button fire: the robot fires each ball when every check passes). */
    void setFire(boolean held);

    /** True while a gate cycle runs. */
    boolean firing();

    void setLift(boolean up);

    boolean liftAtTarget();

    /** Balls held now (S1 entries minus S2 shot edges). */
    int held();

    /** held + unconfirmed + FLOWER tokens (G407 decisions). */
    int limitCount();

    /** True if the GARDEN may start with this many GARDEN balls left (held + unconfirmed + left is 4 or less). */
    boolean gardenStartAllowed(int gardenLeft);

    /** True once the HIVE CELL tip is seen (Limelight tags or the shot-count model); false if unknown. */
    boolean tipSeen();

    /**
     * The AUTO shot-count model: this volley has fired the shot that tips the up CELL. The robot swaps its HIVE state (which CELL
     * is up) and holds fire while the CELL swings and settles.
     */
    void onTipByShotCount();
}
