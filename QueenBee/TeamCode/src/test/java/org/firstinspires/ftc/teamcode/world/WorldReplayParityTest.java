package org.firstinspires.ftc.teamcode.world;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotEquals;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.List;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.config.TuningShadow;
import org.firstinspires.ftc.teamcode.core.LoopContext;
import org.firstinspires.ftc.teamcode.game.Alliance;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.logging.LogRecord;
import org.firstinspires.ftc.teamcode.sim.ball.FieldBalls;
import org.firstinspires.ftc.teamcode.sim.perception.GeometricWebcam;
import org.firstinspires.ftc.teamcode.sim.perception.ScriptedArena;
import org.junit.Test;

/**
 * AUTONOMY.md 3 rule 4 with the webcam pipeline on: the world is a function of logged inputs. A live run (the sim
 * webcam with its errors, balls, robots, FLOWER checks, pickups and volleys) logs the world's inputs each loop through
 * their {@code write}/{@code read} records ({@code WebcamInputs}, {@code MatchInputs}, {@code SuperState},
 * {@code LoopContext}, and the step-5 pose); a fresh world fed only those records gives the same {@link WorldView} bit for
 * bit ({@code doubleToRawLongBits}) in every loop, and a half-pixel change in one frame is found.
 */
public class WorldReplayParityTest {
    private static final int LOOPS = 1_500;

    private static final class Tape {
        final List<byte[]> records = new ArrayList<>();
        final List<Long> hashes = new ArrayList<>();
    }

    private static Tape live() {
        WorldBench b = new WorldBench(Alliance.RED, 81, 25.0, new GeometricWebcam.Options(), PartnerPreset.P0_UNKNOWN);
        FieldBalls.garden(b.sim.balls(), Alliance.RED);
        FieldBalls.looseAfterAuto(b.sim.balls(), 82, 12);
        ScriptedArena arena = new ScriptedArena();
        arena.add(false, false, 2.0, 1.0, 0.0, 0.4, 2.0, 0.6, 2.0, 2.8);
        b.sim.arena = arena;
        Tape tape = new Tape();
        LogRecord r = new LogRecord();
        double t = 0.0;
        for (int k = 0; k < LOOPS; k++) {
            if (k == 50) {
                b.start(MatchInputs.Kind.TELEOP);
            }
            double ang = 0.6 * t;
            double x = 0.95 + 0.55 * Math.cos(ang);
            double y = 1.7 + 1.1 * Math.sin(ang);
            double h = Math.atan2(1.1 * Math.cos(ang), -0.55 * Math.sin(ang));
            long tNs = b.sim.nowNs() + WorldBench.PERIOD_NS;
            b.sim.advanceToNs(tNs);
            b.sim.chassis.place(x, y, h);
            b.state.sup.heldCount = (k / 300) % 4;
            b.state.sup.launchCount = k / 500;
            b.stepAt(tNs);
            r.clear();
            b.in.webcam.write(r);
            b.in.match.write(r);
            b.state.sup.write(r);
            b.ctx.write(r);
            r.putDouble(b.state.xM);
            r.putDouble(b.state.yM);
            r.putDouble(b.state.headingRad);
            r.putDouble(b.state.omegaRadPerS);
            r.putBool(b.state.poseValid);
            r.flip();
            byte[] bytes = new byte[r.length()];
            System.arraycopy(r.bytes(), 0, bytes, 0, r.length());
            tape.records.add(bytes);
            tape.hashes.add(hash(b.model.view()));
            t += 0.02;
        }
        return tape;
    }

    /** Replays the records into a fresh world; returns the first differing loop, or -1. */
    private static int replay(Tape tape, int flipLoop) {
        WorldBench shape = new WorldBench(Alliance.RED, 81, 25.0, new GeometricWebcam.Options(),
                PartnerPreset.P0_UNKNOWN);
        WorldModel w = new WorldModel(new TuningShadow(), shape.camera, PartnerPreset.P0_UNKNOWN);
        Inputs in = new Inputs();
        RobotState state = new RobotState();
        state.tuning = new TuningShadow();
        LoopContext ctx = new LoopContext();
        LogRecord r = new LogRecord();
        for (int k = 0; k < tape.records.size(); k++) {
            byte[] b = tape.records.get(k);
            r.clear();
            r.load(b, 0, b.length);
            in.webcam.read(r);
            in.match.read(r);
            state.sup.read(r);
            ctx.read(r);
            state.xM = r.getDouble();
            state.yM = r.getDouble();
            state.headingRad = r.getDouble();
            state.omegaRadPerS = r.getDouble();
            state.poseValid = r.getBool();
            if (k == flipLoop) {
                for (int d = 0; d < in.webcam.count; d++) {
                    in.webcam.detX[d] += 0.5;
                }
            }
            w.update(in, state, ctx);
            if (hash(w.view()) != tape.hashes.get(k)) {
                return k;
            }
        }
        return -1;
    }

    @Test
    public void theWorldReplaysBitForBitFromLoggedInputs() {
        Tape tape = live();
        assertEquals("first differing loop", -1, replay(tape, -1));
    }

    @Test
    public void aChangedFrameIsFound() {
        Tape tape = live();
        // The first loop whose frame has a detection that the live run used.
        int flip = -1;
        LogRecord r = new LogRecord();
        Inputs probe = new Inputs();
        for (int k = 200; k < tape.records.size() && flip < 0; k++) {
            byte[] b = tape.records.get(k);
            r.clear();
            r.load(b, 0, b.length);
            probe.webcam.read(r);
            long prevKey = probe.webcam.frameKey;
            if (k > 0) {
                byte[] p = tape.records.get(k - 1);
                r.clear();
                r.load(p, 0, p.length);
                Inputs prev = new Inputs();
                prev.webcam.read(r);
                if (prev.webcam.frameKey != prevKey && probe.webcam.count > 0) {
                    flip = k;
                }
            }
        }
        assertTrue("a loop with a fresh frame and a detection", flip > 0);
        int diff = replay(tape, flip);
        assertNotEquals("the change must show", -1, diff);
        assertTrue(diff >= flip);
    }

    /** A hash of everything a {@link WorldView} shows (raw bits of every double). */
    static long hash(WorldView v) {
        long h = 1125899906842597L;
        h = mix(h, v.ballCount());
        for (int i = 0; i < v.ballCount(); i++) {
            h = mix(h, Double.doubleToRawLongBits(v.ballXM(i)));
            h = mix(h, Double.doubleToRawLongBits(v.ballYM(i)));
            h = mix(h, v.ballKind(i).ordinal());
            h = mix(h, Double.doubleToRawLongBits(v.ballConf(i)));
            h = mix(h, Double.doubleToRawLongBits(v.ballSigmaM(i)));
            h = mix(h, v.ballSource(i));
            h = mix(h, v.ballGroup(i));
            h = mix(h, v.ballGroupShape(i));
            h = mix(h, Double.doubleToRawLongBits(v.ballLastSeenS(i)));
        }
        h = mix(h, v.robotCount());
        for (int i = 0; i < v.robotCount(); i++) {
            h = mix(h, Double.doubleToRawLongBits(v.robotXM(i)));
            h = mix(h, Double.doubleToRawLongBits(v.robotYM(i)));
            h = mix(h, Double.doubleToRawLongBits(v.robotVxMps(i)));
            h = mix(h, Double.doubleToRawLongBits(v.robotVyMps(i)));
            h = mix(h, Double.doubleToRawLongBits(v.robotSigmaM(i)));
            h = mix(h, v.robotKind(i).ordinal());
            h = mix(h, Double.doubleToRawLongBits(v.robotConf(i)));
            h = mix(h, Double.doubleToRawLongBits(v.robotStationaryS(i)));
        }
        for (int ix = 0; ix < WorldView.GRID_N; ix++) {
            for (int iy = 0; iy < WorldView.GRID_N; iy++) {
                h = mix(h, Double.doubleToRawLongBits(v.occupancy(ix, iy)));
            }
        }
        for (int b = 0; b < WorldView.FILL_BINS; b++) {
            h = mix(h, Double.doubleToRawLongBits(v.fillPmf(b)));
        }
        h = mix(h, v.midTip() ? 1 : 0);
        h = mix(h, v.ourUpIsAudience() ? 1 : 0);
        h = mix(h, v.allianceTips());
        for (int f = 0; f < WorldView.FLOWERS; f++) {
            h = mix(h, v.flowerState(f).ordinal());
            h = mix(h, Double.doubleToRawLongBits(v.flowerPollenMean(f)));
            h = mix(h, v.flowerFresh(f) ? 1 : 0);
            h = mix(h, Double.doubleToRawLongBits(v.flowerLastCheckS(f)));
        }
        h = mix(h, v.partnerPreset().ordinal());
        h = mix(h, v.worldVersion());
        h = mix(h, Double.doubleToRawLongBits(v.frameAgeS()));
        return h;
    }

    private static long mix(long h, long v) {
        h ^= v;
        h *= 0x100000001b3L;
        return h ^ (h >>> 29);
    }
}
