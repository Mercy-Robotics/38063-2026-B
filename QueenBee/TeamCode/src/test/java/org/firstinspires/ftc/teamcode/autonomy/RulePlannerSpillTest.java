package org.firstinspires.ftc.teamcode.autonomy;

import static org.junit.Assert.assertEquals;

import org.firstinspires.ftc.teamcode.auto.plan.Horizon;
import org.firstinspires.ftc.teamcode.auto.plan.LegTimes;
import org.firstinspires.ftc.teamcode.auto.plan.PlanResult;
import org.firstinspires.ftc.teamcode.auto.plan.WorldSnapshot;
import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.nav.SpillKeepOut;
import org.firstinspires.ftc.teamcode.teleop.ShotSpots;
import org.firstinspires.ftc.teamcode.world.BallKind;
import org.firstinspires.ftc.teamcode.world.WorldView;
import org.junit.Test;

/** G409: while our CELL may spill, the planner picks a ball elsewhere. */
public class RulePlannerSpillTest {
    @Test
    public void aBallUnderTheTippingCellIsLeftForAnother() {
        RulePlanner rules = new RulePlanner(LegTimes.STRAIGHT, new ShotSpots());
        rules.context(Alliance.RED, 100.0, null);
        WorldSnapshot w = new WorldSnapshot();
        w.xM = 0.35;
        w.yM = 0.9;
        w.ourUpIsAudience = true;
        double under = FieldConfig.HIVE_RED_CENTER_X_M - 0.5;
        w.addBall(under, 0.9, BallKind.POLLEN.ordinal(), 1.0, WorldView.SOURCE_SEEN);
        w.addBall(0.5, 3.0, BallKind.POLLEN.ordinal(), 1.0, WorldView.SOURCE_SEEN);
        SpillKeepOut spill = new SpillKeepOut();
        spill.update(1.0, true, true, false);
        spill.update(1.5, true, true, true);
        spill.update(2.0, true, true, true);
        w.spill = spill;
        PlanResult out = new PlanResult();
        rules.post(w, Horizon.TELEOP);
        rules.poll(out);
        assertEquals(3.0, out.first.yM + RulePlanner.APPROACH_M * Math.sin(out.first.headingRad), 0.05);
    }
}
