package org.firstinspires.ftc.teamcode.autonomy;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotEquals;

import org.firstinspires.ftc.teamcode.auto.plan.Horizon;
import org.firstinspires.ftc.teamcode.auto.plan.LegTimes;
import org.firstinspires.ftc.teamcode.auto.plan.PlanResult;
import org.firstinspires.ftc.teamcode.auto.plan.Task;
import org.firstinspires.ftc.teamcode.auto.plan.TaskKind;
import org.firstinspires.ftc.teamcode.auto.plan.WorldSnapshot;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.teleop.ShotSpots;
import org.junit.Test;

/** With no ball in view the planner sends the robot to look somewhere new, and remembers where it has looked. */
public class RulePlannerScanTest {
    private final RulePlanner rules = new RulePlanner(LegTimes.STRAIGHT, new ShotSpots());
    private final WorldSnapshot w = new WorldSnapshot();

    private String scanThenArrive() {
        PlanResult out = new PlanResult();
        rules.context(Alliance.RED, 100.0, null);
        rules.post(w, Horizon.TELEOP);
        rules.poll(out);
        Task t = out.first;
        assertEquals(TaskKind.SCAN, t.kind);
        w.xM = t.xM;
        w.yM = t.yM;
        w.headingRad = t.headingRad;
        w.tS += 0.5;
        return t.xM + " " + t.yM + " " + t.headingRad;
    }

    @Test
    public void aLookIsNotOverUntilTheRobotFacesThePlace() {
        w.xM = 2.06;
        w.yM = 2.76;
        w.tS = 100.0;
        PlanResult out = new PlanResult();
        rules.context(Alliance.RED, 100.0, null);
        rules.post(w, Horizon.TELEOP);
        rules.poll(out);
        int first = out.first.targetId;
        w.xM = out.first.xM;
        w.yM = out.first.yM;
        double heading = out.first.headingRad;
        w.headingRad = heading + 2.0;
        w.tS += 0.5;
        rules.post(w, Horizon.TELEOP);
        rules.poll(out);
        assertEquals("still turning to it", first, out.first.targetId);
        w.headingRad = heading;
        w.tS += 0.5;
        rules.post(w, Horizon.TELEOP);
        rules.poll(out);
        assertNotEquals(first, out.first.targetId);
    }

    @Test
    public void noTwoScansInARowAtTheSamePoseAndHeading() {
        w.xM = 2.06;
        w.yM = 2.76;
        w.tS = 100.0;
        String first = scanThenArrive();
        String second = scanThenArrive();
        String third = scanThenArrive();
        assertNotEquals(first, second);
        assertNotEquals(second, third);
        assertNotEquals("what was looked at is remembered", first, third);
    }
}
