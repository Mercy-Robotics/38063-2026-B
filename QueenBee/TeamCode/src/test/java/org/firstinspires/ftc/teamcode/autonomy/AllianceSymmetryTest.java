package org.firstinspires.ftc.teamcode.autonomy;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.auto.plan.DetourLegTimes;
import org.firstinspires.ftc.teamcode.auto.plan.Horizon;
import org.firstinspires.ftc.teamcode.auto.plan.LegTimes;
import org.firstinspires.ftc.teamcode.auto.plan.PlanResult;
import org.firstinspires.ftc.teamcode.auto.plan.PlannerConfig;
import org.firstinspires.ftc.teamcode.auto.plan.PlannerService;
import org.firstinspires.ftc.teamcode.auto.plan.Task;
import org.firstinspires.ftc.teamcode.auto.plan.TaskKind;
import org.firstinspires.ftc.teamcode.auto.plan.WorldSnapshot;
import org.firstinspires.ftc.teamcode.core.ComputeWorker;
import org.firstinspires.ftc.teamcode.core.NanoSource;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.game.FieldFrames;
import org.firstinspires.ftc.teamcode.teleop.ShotSpots;
import org.firstinspires.ftc.teamcode.world.BallKind;
import org.firstinspires.ftc.teamcode.world.FlowerState;
import org.firstinspires.ftc.teamcode.world.PartnerPreset;
import org.firstinspires.ftc.teamcode.world.TrackKind;
import org.firstinspires.ftc.teamcode.world.WorldTable;
import org.firstinspires.ftc.teamcode.world.WorldView;
import org.junit.Test;

import java.util.EnumSet;

/** The field turns half a turn between alliances, so BLUE must plan what RED plans in the turned world. */
public class AllianceSymmetryTest {
    private static final double S = FieldFrames.SIZE_M;

    /** One world written for RED; {@code blue} turns it half a turn and swaps the NECTAR colors. */
    private static final class Case {
        double x;
        double y;
        double h;
        int held;
        boolean up;
        boolean partner;
        boolean noBalls;
        double timeLeftS = 100.0;

        @Override
        public String toString() {
            return "at " + x + ", " + y + " held " + held + " audienceUp " + up + " partner " + partner + " left "
                    + timeLeftS + (noBalls ? " no balls" : "");
        }

        WorldSnapshot snapshot(boolean blue, boolean redFrame, Horizon horizon, double tS) {
            WorldTable w = new WorldTable();
            double[][] balls = {{1.0, 0.7}, {1.1, 0.75}, {0.5, 2.6}, {1.4, 3.1}, {0.8, 1.4}};
            BallKind[] kinds = {BallKind.POLLEN, BallKind.POLLEN, blue ? BallKind.NECTAR_BLUE : BallKind.NECTAR_RED,
                    BallKind.POLLEN, blue ? BallKind.NECTAR_RED : BallKind.NECTAR_BLUE};
            for (int i = 0; i < balls.length; i++) {
                w.ballX[i] = blue ? S - balls[i][0] : balls[i][0];
                w.ballY[i] = blue ? S - balls[i][1] : balls[i][1];
                w.ballKind[i] = kinds[i];
                w.ballConf[i] = 1.0;
                w.ballSource[i] = WorldView.SOURCE_SEEN;
            }
            w.ballCount = noBalls ? 0 : balls.length;
            if (partner) {
                w.robotX[0] = blue ? S - 0.9 : 0.9;
                w.robotY[0] = blue ? S - 2.0 : 2.0;
                w.robotRadius[0] = 0.23;
                w.robotKind[0] = TrackKind.PARTNER;
                w.robotStationaryS[0] = 5.0;
                w.robotCount = 1;
            }
            w.partnerPreset = partner ? PartnerPreset.P6_DONOR : PartnerPreset.P0_UNKNOWN;
            w.ourUpIsAudience = blue ? !up : up; // in the field frame the turned HIVE is up on the other side
            for (int f = 0; f < WorldView.FLOWERS; f++) {
                w.flowerState[f] = FlowerState.FULL; // indexed as ours and theirs, so not turned
                w.flowerPollenMean[f] = 4.0;
            }
            RobotState s = new RobotState();
            s.xM = blue ? S - x : x;
            s.yM = blue ? S - y : y;
            s.headingRad = blue ? FieldFrames.wrapRad(h + Math.PI) : h;
            s.poseTrusted = true;
            s.sup.heldCount = held;
            s.sup.countKnown = true;
            WorldSnapshot out = new WorldSnapshot();
            out.blue = redFrame && blue;
            out.fill(w, s, tS, horizon, 1L);
            return out;
        }
    }

    private static Case[] cases() {
        java.util.List<Case> all = new java.util.ArrayList<>();
        double[][] poses = {{0.9, 1.8, 0.3}, {0.6, 0.6, 2.0}, {1.2, 3.0, -1.2}};
        for (double[] p : poses) {
            for (int held : new int[] {0, 2, 4}) {
                for (int flags = 0; flags < 8; flags++) {
                    Case c = new Case();
                    c.x = p[0];
                    c.y = p[1];
                    c.h = p[2];
                    c.held = held;
                    c.up = (flags & 1) != 0;
                    c.partner = (flags & 2) != 0;
                    c.noBalls = (flags & 4) != 0;
                    all.add(c);
                }
            }
        }
        return all.toArray(new Case[0]);
    }

    private static Task teleop(Case c, Alliance a) {
        RulePlanner rules = new RulePlanner(LegTimes.STRAIGHT, new ShotSpots());
        rules.context(a, c.timeLeftS, null);
        WorldSnapshot w = c.snapshot(a == Alliance.BLUE, false, Horizon.TELEOP, 50.0);
        rules.post(w, c.timeLeftS < 30.0 ? Horizon.ENDGAME : Horizon.TELEOP);
        PlanResult out = new PlanResult();
        assertTrue(rules.poll(out));
        return out.first;
    }

    @Test
    public void teleopPlansTurnWithTheField() {
        EnumSet<TaskKind> seen = EnumSet.noneOf(TaskKind.class);
        for (Case c : cases()) {
            for (double left : new double[] {100.0, 13.0, 5.0}) {
                c.timeLeftS = left;
                Task r = teleop(c, Alliance.RED);
                Task b = teleop(c, Alliance.BLUE);
                seen.add(r.kind);
                assertEquals(c + " kind", r.kind, b.kind);
                assertEquals(c + " " + r.kind + " target", r.targetId, b.targetId);
                assertEquals(c + " " + r.kind + " count", r.count, b.count);
                assertEquals(c + " " + r.kind + " x", S - r.xM, b.xM, 1e-9);
                assertEquals(c + " " + r.kind + " y", S - r.yM, b.yM, 1e-9);
                assertEquals(c + " " + r.kind + " heading", 0.0,
                        FieldFrames.wrapRad(b.headingRad - r.headingRad - Math.PI), 1e-9);
            }
        }
        assertTrue("shots, pickups, looks, and parking are all covered: " + seen,
                seen.containsAll(EnumSet.of(TaskKind.SHOOT, TaskKind.COLLECT_SEEN, TaskKind.SCAN, TaskKind.PARK)));
    }

    /** The AUTO planner works in the RED frame (the executor turns its goals), so the two plans must be the same. */
    private static String auto(Case c, boolean blue) {
        PlannerConfig cfg = PlannerConfig.defaults();
        NanoSource fixed = () -> 0L;
        ComputeWorker worker = ComputeWorker.inline(fixed);
        PlannerService p = new PlannerService(worker, fixed, cfg, new DetourLegTimes(LegTimes.STRAIGHT));
        p.post(c.snapshot(blue, true, Horizon.AUTO, 2.0), Horizon.AUTO);
        worker.runInline(Integer.MAX_VALUE);
        PlanResult r = new PlanResult();
        assertTrue(p.poll(r));
        StringBuilder b = new StringBuilder();
        for (int i = 0; i < r.sequenceLength; i++) {
            Task t = r.sequence(i);
            b.append(String.format(" | %s %d %d %.6f %.6f %.4f", t.kind, t.targetId, t.count, t.xM, t.yM,
                    Math.cos(t.headingRad) + 2.0 * Math.sin(t.headingRad)));
        }
        return b.toString();
    }

    @Test
    public void autoPlansAreTheSameInTheRedFrame() {
        for (Case c : cases()) {
            assertEquals(c.toString(), auto(c, false), auto(c, true));
        }
    }
}
