package org.firstinspires.ftc.teamcode.auto.exec;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.auto.plan.SpillFallZone;
import org.firstinspires.ftc.teamcode.auto.plan.TaskKind;
import org.firstinspires.ftc.teamcode.config.TuningShadow;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.io.DriveOutputs;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.localization.Trust;
import org.firstinspires.ftc.teamcode.nav.DriveGoal;
import org.firstinspires.ftc.teamcode.world.WorldStep;
import org.firstinspires.ftc.teamcode.world.WorldTable;
import org.firstinspires.ftc.teamcode.world.WorldView;
import org.junit.Before;
import org.junit.Test;

/**
 * The AUTO drive step's G409 fall hold (AUTO-ROUTES.md 3, SpillFallZone): when the world sees our HIVE start a TIP, for
 * {@link SpillFallZone#FALL_S} a leg whose footprint is in the tipping CELL's keep-out, or would enter it, holds still;
 * the CELL is the one that was up before the TIP; outside the window, or away from that CELL, the leg drives.
 */
public class AutoDriveFallHoldTest {
    /** A world whose mid-tip flag and up side the test sets. */
    static final class TipWorld implements WorldStep {
        final WorldTable table = new WorldTable();

        @Override
        public void update(Inputs in, RobotState state, LoopContext ctx) {
        }

        @Override
        public WorldView view() {
            return table;
        }
    }

    private TipWorld world;
    private DriveGoal goal;
    private AutoDriveStep drive;
    private Inputs in;
    private RobotState s;
    private LoopContext ctx;
    private DriveOutputs out;

    @Before
    public void setUp() {
        world = new TipWorld();
        goal = new DriveGoal();
        drive = new AutoDriveStep(goal, new TuningShadow());
        drive.setAvoidance(null, world);
        in = new Inputs();
        in.match.phase = MatchInputs.Phase.RUNNING;
        s = new RobotState();
        s.poseValid = true;
        s.loc.trust = Trust.LOCKED;
        ctx = new LoopContext();
        out = new DriveOutputs();
    }

    private void at(double x, double y, double h, double gx, double gy) {
        s.xM = x;
        s.yM = y;
        s.headingRad = h;
        goal.mode = DriveGoal.MODE_POSE;
        goal.goalXM = gx;
        goal.goalYM = gy;
        goal.goalHeadingRad = h;
        goal.taskKind = TaskKind.COLLECT_LANE.ordinal();
    }

    private void loop(double tS) {
        ctx.dtS = tS - ctx.tS;
        ctx.tS = tS;
        drive.step(in, s, ctx, out);
    }

    @Test
    public void aLegInTheTippingCellsKeepOutHoldsForTheFallWindow() {
        // red, the rear CELL up; standing inside its keep-out, driving toward the audience wall
        world.table.ourUpIsAudience = false;
        assertTrue(AutoDriveStep.inFallZone(true, false, 1.2, 2.6, 0.0));
        at(1.2, 2.6, -Math.PI / 2.0, 1.2, 0.5);
        loop(0.02);
        loop(0.04);
        assertFalse("no TIP: the leg drives", out.isZero());
        // the world sees the TIP (its up side may flip during the swing: the CELL is the one up before it)
        world.table.midTip = true;
        world.table.ourUpIsAudience = true;
        loop(0.06);
        assertTrue("held in the fall window", drive.fallHolding());
        assertTrue(out.isZero());
        loop(0.06 + SpillFallZone.FALL_S - 0.05);
        assertTrue("still held near the end of the window", drive.fallHolding());
        loop(0.06 + SpillFallZone.FALL_S + 0.05);
        assertFalse("the window ended: the leg resumes", drive.fallHolding());
        assertFalse(out.isZero());
    }

    @Test
    public void aLegAwayFromTheTippingCellDrives() {
        // red, the audience CELL up; near the rear wall, outside the audience keep-out, driving along the wall
        world.table.ourUpIsAudience = true;
        assertFalse(AutoDriveStep.inFallZone(true, true, 0.4, 3.3, 0.0));
        at(0.4, 3.3, 0.0, 0.9, 3.3);
        loop(0.02);
        world.table.midTip = true;
        loop(0.04);
        loop(0.06);
        assertFalse("the leg stays out of the keep-out: no hold", drive.fallHolding());
        assertFalse(out.isZero());
    }
}
