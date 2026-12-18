package org.firstinspires.ftc.teamcode.sim.view;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.core.KineticPort;
import org.firstinspires.ftc.teamcode.logging.AScopeContract;
import org.firstinspires.ftc.teamcode.logging.AScopeFrame;
import org.firstinspires.ftc.teamcode.logging.AScopeView;
import org.firstinspires.ftc.teamcode.logging.WpiStruct;
import org.firstinspires.ftc.teamcode.nav.PathResult;
import org.firstinspires.ftc.teamcode.sim.Scenarios;
import org.firstinspires.ftc.teamcode.sim.ball.Ball;
import org.firstinspires.ftc.teamcode.sim.ball.BallWorld;
import org.firstinspires.ftc.teamcode.sim.teleop.SimCalibration;
import org.firstinspires.ftc.teamcode.sim.teleop.TeleOpRun;
import org.firstinspires.ftc.teamcode.sim.world.Arena;
import org.firstinspires.ftc.teamcode.sim.world.Cycler;
import org.firstinspires.ftc.teamcode.sim.world.Defender;
import org.firstinspires.ftc.teamcode.sim.world.Scripted;
import org.firstinspires.ftc.teamcode.sim.world.SimAgent;
import org.firstinspires.ftc.teamcode.world.BallKind;
import org.firstinspires.ftc.teamcode.world.TrackKind;
import org.firstinspires.ftc.teamcode.world.WorldTable;
import org.firstinspires.ftc.teamcode.world.WorldView;
import org.junit.AfterClass;
import org.junit.BeforeClass;
import org.junit.Test;

import java.util.List;
import java.util.Map;

/**
 * A recorded TeleOp run with the sim arena (AUTONOMY.md 11 and 14): a scripted partner, a CYCLER, and a DEFENDER, a world
 * table fed from the arena's truth as a stand-in for the robot's world model, a two-segment path, and the standard
 * component rig. The recording has {@code AScope/Field/Partner} and {@code Opponents} equal to the agents' truth through
 * the frame transform, {@code Sim/Partner/Pose} following the partner agent, the tracks, the ball map by kind, the path,
 * and the five component poses (unit quaternions); every struct payload whole and every timestamp rising; and the
 * recorder changes nothing in the world (the same world and arena hash with it off).
 */
public class ArenaRecordingTest {
    static final long SEED = 11L;
    static final double PLAY_S = 8.0;

    private static IndependentWpilog log;
    private static double[] partnerEnd;
    private static double[][] opponentsEnd;
    private static long hashOn;
    private static long hashOff;

    @BeforeClass
    public static void record() {
        SimCalibration.apply();
        try {
            hashOn = run(true);
            hashOff = run(false);
        } finally {
            SimCalibration.restore();
        }
    }

    @AfterClass
    public static void release() {
        log = null;
    }

    private static long run(boolean recordIt) {
        TeleOpRun run = Scenarios.teleopAutoScoreSolo(SEED, KineticPort.NONE);
        Arena a = Arena.attach(run.world);
        double s = 3.6576;
        SimAgent partner = a.add(true, true, 0.25, 2.2, 0.0, Scripted.of(new double[][]{
                {38.5, 0.25, 2.2, 0.0}, {42.0, 0.25, 2.75, 0.0}}));
        a.add(false, false, s - 0.6, s - 0.4, -0.5 * Math.PI, new Cycler(s - 1.0, s - 1.0, Math.PI, s - 0.25,
                s - 2.75, Math.PI, Arena.TELEOP_START_S, Arena.MATCH_END_S - 6.0));
        a.add(false, false, s - 1.4, s - 0.24, -0.5 * Math.PI, Defender.audienceFace(true, Arena.TELEOP_START_S + 60.0));
        WorldTable table = new WorldTable();
        PathResult path = AutonomyViewTest.twoSegments();
        SimRecorder rec = null;
        if (recordIt) {
            rec = new SimRecorder(run.runner, "arena", AScopeFrame.manual(), HiveView.manual());
            rec.setWorld(table);
            rec.setPath(path);
            rec.setRig(AScopeView.Rig.standard());
        }
        final SimRecorder r = rec;
        run.perLoop(() -> {
            feed(table, a, run.balls);
            if (r != null) {
                r.tick();
            }
        });
        run.init(Scenarios.TELEOP_INIT_S);
        run.start();
        a.teleopStartsNow();
        run.play(PLAY_S);
        if (r != null) {
            r.frame(run.world.nowNs());
            log = new IndependentWpilog(r.bytes());
            partnerEnd = new double[]{partner.xM, partner.yM, partner.headingRad};
            opponentsEnd = new double[2][];
            for (int i = 1; i <= 2; i++) {
                SimAgent g = a.agent(i);
                opponentsEnd[i - 1] = new double[]{g.xM, g.yM, g.headingRad};
            }
        }
        return run.world.stateHash() * 31 + a.hash();
    }

    /** The arena's truth as a world table (tracks: the agents; balls: the floor balls by kind). */
    static void feed(WorldTable t, Arena a, BallWorld balls) {
        t.robotCount = Math.min(a.agentCount(), WorldView.MAX_ROBOTS);
        for (int i = 0; i < t.robotCount; i++) {
            SimAgent g = a.agent(i);
            t.robotX[i] = g.xM;
            t.robotY[i] = g.yM;
            t.robotVx[i] = g.vxMps;
            t.robotVy[i] = g.vyMps;
            t.robotKind[i] = g.partner ? TrackKind.PARTNER : TrackKind.OPPONENT;
        }
        int n = 0;
        for (int i = 0; i < balls.size() && n < WorldView.MAX_BALLS; i++) {
            Ball b = balls.ball(i);
            if (b.where != Ball.Where.FLOOR) {
                continue;
            }
            t.ballX[n] = b.x;
            t.ballY[n] = b.y;
            t.ballKind[n] = b.piece == Ball.POLLEN ? BallKind.POLLEN
                    : b.color == org.firstinspires.ftc.teamcode.game.Alliance.RED ? BallKind.NECTAR_RED
                    : BallKind.NECTAR_BLUE;
            n++;
        }
        t.ballCount = n;
    }

    @Test
    public void theRecorderChangesNothing() {
        assertEquals(hashOff, hashOn);
    }

    @Test
    public void partnerAndOpponentsAreTheAgentsTruth() {
        AScopeFrame fr = AScopeFrame.manual();
        IndependentWpilog.Entry p = log.entry(AScopeContract.PARTNER);
        assertNotNull(p);
        assertEquals(WpiStruct.POSE3D, p.type);
        assertEquals(AScopeContract.META_PARTNER, p.metadata);
        Map<String, Double> last = log.decodeAll(p.type, p.payloads.get(p.payloads.size() - 1)).get(0);
        assertEquals(fr.x(partnerEnd[0], partnerEnd[1]), last.get("translation.x"), 1e-9);
        assertEquals(fr.y(partnerEnd[0], partnerEnd[1]), last.get("translation.y"), 1e-9);
        double h = AScopeFrame.heading(partnerEnd[2]);
        assertEquals(Math.cos(h / 2), last.get("rotation.q.w"), 1e-9);
        assertEquals(Math.sin(h / 2), last.get("rotation.q.z"), 1e-9);
        assertTrue("the partner drove: " + p.payloads.size() + " records", p.payloads.size() > 10);

        IndependentWpilog.Entry o = log.entry(AScopeContract.OPPONENTS);
        assertNotNull(o);
        assertEquals(WpiStruct.POSE3D_ARRAY, o.type);
        List<Map<String, Double>> opp = log.decodeAll(o.type, o.payloads.get(o.payloads.size() - 1));
        assertEquals(2, opp.size());
        for (int i = 0; i < 2; i++) {
            assertEquals(fr.x(opponentsEnd[i][0], opponentsEnd[i][1]), opp.get(i).get("translation.x"), 1e-9);
        }

        IndependentWpilog.Entry sp = log.entry(SimRecorder.PARTNER);
        double[] v = log.doubles(sp.payloads.get(sp.payloads.size() - 1));
        assertEquals("Sim/Partner/Pose follows the agent", partnerEnd[0] * SimRecorder.M_TO_IN, v[0], 1e-9);
        assertEquals(partnerEnd[1] * SimRecorder.M_TO_IN, v[1], 1e-9);
    }

    @Test
    public void theBeliefEntriesAndTheComponentsAreThere() {
        IndependentWpilog.Entry t = log.entry(AScopeContract.TRACK_ROBOTS);
        assertNotNull(t);
        assertEquals(3, log.decodeAll(t.type, t.payloads.get(t.payloads.size() - 1)).size());
        assertTrue("10 Hz: " + t.payloads.size(), t.payloads.size() >= 5 * PLAY_S);
        int balls = 0;
        for (int k = 0; k < AScopeContract.TRACK_BALL_KINDS; k++) {
            String name = AScopeContract.trackBallName(k);
            IndependentWpilog.Entry e = log.entry(name);
            assertNotNull(name, e);
            balls += log.decodeAll(e.type, e.payloads.get(e.payloads.size() - 1)).size();
        }
        assertTrue("the floor balls: " + balls, balls >= 8);
        IndependentWpilog.Entry path = log.entry(AScopeContract.PATH_ACTIVE);
        assertNotNull(path);
        assertEquals(2 * AScopeView.Autonomy.PATH_SAMPLES_PER_SEGMENT + 1,
                log.decodeAll(path.type, path.payloads.get(0)).size());
        IndependentWpilog.Entry c = log.entry(AScopeContract.COMPONENTS);
        assertNotNull(c);
        for (byte[] payload : c.payloads) {
            List<Map<String, Double>> poses = log.decodeAll(c.type, payload);
            assertEquals(5, poses.size());
            for (Map<String, Double> m : poses) {
                double n = m.get("rotation.q.w") * m.get("rotation.q.w") + m.get("rotation.q.x") * m.get("rotation.q.x")
                        + m.get("rotation.q.y") * m.get("rotation.q.y") + m.get("rotation.q.z") * m.get("rotation.q.z");
                assertEquals("a unit quaternion", 1.0, n, 1e-9);
            }
        }
    }

    @Test
    public void structsAreWholeAndTimesRise() {
        for (IndependentWpilog.Entry e : log.byName.values()) {
            for (int i = 1; i < e.times.size(); i++) {
                assertTrue(e.name + " time rises", e.times.get(i) >= e.times.get(i - 1));
            }
            if (e.type.startsWith("struct:")) {
                int size = log.structSize(e.type.substring(7).replace("[]", ""));
                for (byte[] p : e.payloads) {
                    assertEquals(e.name, 0, p.length % size);
                    if (!e.type.endsWith("[]")) {
                        assertEquals(e.name, size, p.length);
                    }
                }
            }
        }
    }
}
