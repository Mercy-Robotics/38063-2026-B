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
import org.firstinspires.ftc.teamcode.nav.avoid.RuleAvoider;
import org.firstinspires.ftc.teamcode.world.PartnerPreset;
import org.firstinspires.ftc.teamcode.world.TrackKind;
import org.firstinspires.ftc.teamcode.world.WorldStep;
import org.firstinspires.ftc.teamcode.world.WorldTable;
import org.firstinspires.ftc.teamcode.world.WorldView;
import org.junit.Before;
import org.junit.Test;

/**
 * The G409 fall hold: a leg in or into the keep-out of the CELL that was up before the TIP holds still for {@link
 * SpillFallZone#FALL_S}; any other leg drives.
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
        // red, the rear CELL up; outside its keep-out, driving up the lane into it
        world.table.ourUpIsAudience = false;
        assertFalse(AutoDriveStep.inFallZone(true, false, 0.6, 1.0, 0.0));
        at(0.6, 1.0, Math.PI / 2.0, 0.6, 2.6);
        while (!AutoDriveStep.inFallZone(true, false, s.xM, s.yM + 0.01, s.headingRad)) {
            s.yM += 0.01;
        }
        loop(0.02);
        loop(0.04);
        assertFalse("no TIP: the leg drives", out.isZero());
        // the up side may flip during the swing: the CELL is the one up before it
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
    public void aStandingPartnerIsAFixtureAndAMovingOneIsTraffic() {
        drive.setAvoidance(new org.firstinspires.ftc.teamcode.nav.avoid.RuleAvoider(), world);
        world.table.robotCount = 1;
        world.table.robotX[0] = 0.23;
        world.table.robotY[0] = 2.146;
        world.table.robotRadius[0] = 0.2286 * Math.sqrt(2.0);
        world.table.robotConf[0] = 1.0;
        world.table.robotKind[0] = org.firstinspires.ftc.teamcode.world.TrackKind.PARTNER;
        // down the lane between the partner and the HIVE
        at(0.79, 2.2, Math.PI, 0.79, 1.0);
        loop(0.02);
        loop(0.04);
        assertFalse("past a standing partner", out.isZero());
        world.table.robotVy[0] = 0.5;
        loop(0.06);
        loop(0.20);
        assertTrue("a moving one is the avoider's", drive.avoid().scale < 1.0);
    }

    /** An AUTO leg down the lane at speed, one track in the world; returns the avoider's share of the speed. */
    private double laneScale(PartnerPreset preset, TrackKind kind, double tx, double ty) {
        drive.setAvoidance(new RuleAvoider(), world);
        in.match.opModeKind = MatchInputs.Kind.AUTO;
        world.table.partnerPreset = preset;
        world.table.robotCount = 1;
        world.table.robotX[0] = tx;
        world.table.robotY[0] = ty;
        world.table.robotRadius[0] = 0.2286 * Math.sqrt(2.0);
        world.table.robotConf[0] = 1.0;
        world.table.robotKind[0] = kind;
        at(0.79, 2.2, Math.PI, 0.79, 1.0);
        s.vyMPerS = -1.2;
        loop(0.02);
        loop(0.04);
        return drive.avoid().scale;
    }

    @Test
    public void aTrackAtTheDonorsPlaceIsTheDonorBesideTheLane() {
        assertTrue(laneScale(PartnerPreset.P6_DONOR, TrackKind.UNKNOWN, 0.30, 2.05) > 0.99);
    }

    @Test
    public void aDonorTrackThatOnlyCoastsMayStillBeTheDonor() {
        assertTrue("sure of its place: another robot", laneScale(PartnerPreset.P6_DONOR, TrackKind.PARTNER, 0.79, 1.5) < 0.5);
        world.table.robotSigma[0] = 1.5;
        assertTrue(laneScale(PartnerPreset.P6_DONOR, TrackKind.PARTNER, 0.79, 1.5) > 0.99);
    }

    @Test
    public void aTrackCenteredOnAWallIsNoRobot() {
        drive.setAvoidance(new RuleAvoider(), world);
        in.match.opModeKind = MatchInputs.Kind.AUTO;
        world.table.partnerPreset = PartnerPreset.P7_NO_SHOW;
        world.table.robotCount = 1;
        world.table.robotX[0] = 0.15;
        world.table.robotY[0] = 1.2;
        world.table.robotRadius[0] = 0.3;
        world.table.robotConf[0] = 1.0;
        at(0.4, 1.6, -Math.PI / 2.0, 0.4, 0.6);
        loop(0.02);
        loop(0.04);
        assertTrue(drive.avoid().scale > 0.99);
        world.table.robotX[0] = 0.25; // a robot can stand there
        loop(0.06);
        assertTrue(drive.avoid().scale < 0.5);
    }

    @Test
    public void anOpponentCrossingTheLaneIsAvoidedWithADonor() {
        world.table.robotVx[0] = -0.5;
        assertTrue(laneScale(PartnerPreset.P6_DONOR, TrackKind.OPPONENT, 0.79, 1.5) < 0.5);
    }

    @Test
    public void aRobotInTheLaneIsAvoidedWithANoShow() {
        assertTrue(laneScale(PartnerPreset.P7_NO_SHOW, TrackKind.UNKNOWN, 0.79, 1.5) < 0.5);
    }

    @Test
    public void aPartnerStandingElsewhereIsAvoidedWithADonor() {
        assertTrue(laneScale(PartnerPreset.P6_DONOR, TrackKind.PARTNER, 0.79, 1.5) < 0.5);
    }

    @Test
    public void aLaneCornerIsTakenSlowEnoughToStopShortOfTheDonor() {
        drive.setAvoidance(new RuleAvoider(), world);
        in.match.opModeKind = MatchInputs.Kind.AUTO;
        world.table.partnerPreset = PartnerPreset.P6_DONOR;
        goal.tolRad = Math.PI; // a corner, not a stop
        at(1.4, 2.75, Math.PI, 0.79, 2.75);
        s.vxMPerS = -1.2;
        loop(0.02);
        assertTrue("far from it: no braking", drive.avoid().vxMps < -1.0);
        s.xM = 0.95;
        loop(0.04);
        assertTrue("near it: under the speed that stops in time", drive.avoid().vxMps > -0.7);
    }

    @Test
    public void aRobotAlreadyUnderTheTippingCellDrivesOn() {
        world.table.ourUpIsAudience = false;
        assertTrue(AutoDriveStep.inFallZone(true, false, 1.2, 2.6, 0.0));
        at(1.2, 2.6, -Math.PI / 2.0, 0.6, 2.6);
        loop(0.02);
        world.table.midTip = true;
        loop(0.04);
        loop(0.06);
        assertFalse(drive.fallHolding());
        assertFalse(out.isZero());
    }

    @Test
    public void aLegAwayFromTheTippingCellDrives() {
        // red, the audience CELL up; near the rear wall, outside its keep-out, driving along the wall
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
