package org.firstinspires.ftc.teamcode.superstructure;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.game.BallQueue;
import org.firstinspires.ftc.teamcode.game.BallType;
import org.firstinspires.ftc.teamcode.sim.ball.GateCrankTruth;
import org.firstinspires.ftc.teamcode.subsystems.FlywheelSpeed;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.junit.Test;

/**
 * S2 stays blocked through a gate turn: a wheel dip says that the ball left, so the beam is to blame or the balls touch;
 * no dip is a GATE_FAULT. The crank truth, a wheel read through its encoder window, and the machines wired as in
 * {@link Superstructure}.
 */
public class GateDipTest {
    private static final double[] LOOPS = {0.015, 0.02, 0.025};
    private static final double STEP = 0.0005;
    private static final double W = 195.0;
    /** The simulated launch at {@link #W} rad/s: the wheel loses 1.9% to a POLLEN and 2.8% to a NECTAR. */
    private static final double POLLEN_DIP = 0.019;
    private static final double NECTAR_DIP = 0.028;
    /** Release to the wheels (s) [est]. */
    private static final double CLIMB_S = 0.08;
    /** The wheel's recovery (s) [est]. */
    private static final double WHEEL_TAU_S = 0.25;

    private static final class Rig {
        final double dt;
        final GateCrankTruth crank = new GateCrankTruth(1L, false);
        final FlywheelSpeed speed = new FlywheelSpeed(0.1);
        final FireMachine fire = new FireMachine(new GateCrank(), new Escapement());
        final S2Health s2 = new S2Health();
        final IndexMachine index = new IndexMachine();
        final SuperState s = new SuperState();
        final FireMachine.In in = new FireMachine.In();
        final IndexMachine.In ix = new IndexMachine.In();
        final BallType type;
        final double dip;
        double t;
        double w = W;
        double angle;
        int lane;
        int out;
        int turns;
        int retries;
        boolean beamStuck;
        boolean beam;
        boolean dipShot;
        double launchS = Double.NaN;
        /** The battery falls by this share as the first turn starts; the wheel's power follows at the next reading. */
        double sag;
        double level = 1.0;
        double volts = 12.0;
        double readS = Double.NaN;
        /** A dip that no ball makes, in this turn (1 = the first). */
        int falseDipTurn;
        double falseDip = 0.03;
        double climbS = CLIMB_S;

        Rig(double dt, int balls, BallType type, double dip) {
            this.dt = dt;
            this.type = type;
            this.dip = dip;
            lane = balls;
            index.reset(s);
            ix.countEntry = balls;
            ix.countCap = 4;
            in.permit = true;
            in.wheelTargetRadPerS = W;
            in.headType = type;
            beam = true;
            ix.s2Blocked = true;
            for (int i = 0; i < 20; i++) {
                loop();
            }
            in.fireAsked = true;
        }

        void plant() {
            boolean closed = !crank.open();
            crank.step(fire.gate.power(), STEP);
            if (closed && crank.open() && lane > 0) {
                lane--;
                launchS = t + climbS;
            }
            t += STEP;
            if (t >= launchS) {
                launchS = Double.NaN;
                out++;
                w *= 1.0 - dip;
            }
            w += (W * level - w) * STEP / WHEEL_TAU_S;
            angle += w * STEP;
        }

        void loop() {
            for (double end = t + dt - 1e-9; t < end;) {
                plant();
            }
            speed.add(t, Math.floor(angle * Shooter.MAIN_COUNTS_PER_RAD));
            s.clearEvents();
            // the lane turned back takes the balls off S2, and no edge is reported for it
            boolean back = fire.gate.indexerOverride() < 0.0;
            boolean now = beamStuck || lane > 0 && !back;
            ix.s2Rising = now && !beam;
            ix.s2Falling = beam && !now && !back;
            ix.s2Blocked = now;
            beam = now;
            ix.tS = t;
            ix.feeding = fire.feeding();
            ix.dipShot = dipShot;
            ix.s2Fault = s2.faulted();
            dipShot = false;
            index.update(ix, s);
            ix.countEntry = -1;
            s2.update(t, false, ix.s2Rising, now, true, fire.gate.faulted());

            in.tS = t;
            in.dtS = dt;
            in.ballStaged = s.ballStaged;
            in.s2Fault = s2.faulted();
            in.beamDoubt = s2.doubt(now);
            in.held = s.heldCount;
            in.countKnown = s.countKnown;
            in.s2Falling = ix.s2Falling;
            in.wheelRadPerS = speed.valid() ? speed.countsPerS() / Shooter.MAIN_COUNTS_PER_RAD : 0.0;
            if (t >= readS) {
                readS = Double.NaN;
                volts = 12.0 * level;
                level = 1.0;
            }
            in.sampledRadPerS = in.wheelRadPerS;
            in.batteryV = volts;
            SuperState.Fire was = fire.state();
            SuperState.Gate gate = s.gate;
            fire.update(in, s);
            if (fire.dipWithoutEdge()) {
                dipShot = true;
                s2.dipWithoutEdge();
            }
            if (fire.gate.beamStuck()) {
                dipShot = true;
                s2.stuckBlocked();
            }
            if (was != SuperState.Fire.FEED_ONE && fire.feeding()) {
                turns++;
                if (turns == 1 && sag > 0.0) {
                    level = 1.0 - sag;
                    readS = t + 0.2;
                }
                if (turns == falseDipTurn) {
                    falseDipS = t + 0.2;
                }
            }
            if (t >= falseDipS) {
                falseDipS = Double.NaN;
                w *= 1.0 - falseDip;
            }
            if (s.gate == SuperState.Gate.RETRY && gate != SuperState.Gate.RETRY) {
                retries++;
            }
        }

        private double falseDipS = Double.NaN;

        Rig play(double seconds) {
            for (double end = t + seconds; t < end;) {
                loop();
            }
            return this;
        }

        void reload(int balls) {
            lane = balls;
            s.queue.fillUnknown(balls, t, BallQueue.Source.S1);
            s.heldCount = balls;
        }

        @Override
        public String toString() {
            return "loop " + dt + " " + type + " dip " + dip + ": out " + out + " turns " + turns + " retries " + retries
                    + " held " + s.heldCount + " S2 " + s2.why() + " gateFault " + s.gateFault;
        }
    }

    private interface Case {
        void run(double dt, BallType type, double dip);
    }

    /** Both balls at the three loop times, with the usual dip and 30% more. */
    private static void each(Case c) {
        for (double dt : LOOPS) {
            for (double k : new double[] {1.0, 1.3}) {
                c.run(dt, BallType.POLLEN, k * POLLEN_DIP);
                c.run(dt, BallType.OWN_NECTAR, k * NECTAR_DIP);
            }
        }
    }

    @Test
    public void touchingBallsGoOneByOneWithNoRetryAndNoFault() {
        each((dt, type, dip) -> {
            for (int n = 2; n <= 3; n++) {
                Rig r = new Rig(dt, n, type, dip);
                for (int shot = 1; shot <= n; shot++) {
                    for (double end = r.t + 3.0; r.t < end && r.s.launchCount < shot;) {
                        r.loop();
                    }
                    assertEquals(r.toString(), shot, r.s.launchCount);
                    assertTrue("a ball too many, " + r, r.out <= shot);
                    assertEquals(r.toString(), 0, r.retries);
                }
                r.play(3.0);
                assertEquals(r.toString(), n, r.out);
                assertEquals(r.toString(), n, r.turns);
                assertEquals(r.toString(), 0, r.s.heldCount);
                assertFalse(r.toString(), r.s.gateFault);
                assertFalse("a healthy beam, " + r, r.s2.faulted());
            }
        });
    }

    /** At 30% less, a POLLEN's dip is near the encoder's noise: one may be missed, and the next ball then goes too. */
    @Test
    public void aWeakDipNeverEndsInAGateFault() {
        for (double dt : LOOPS) {
            for (double dip : new double[] {0.7 * POLLEN_DIP, 0.7 * NECTAR_DIP}) {
                for (int n = 2; n <= 3; n++) {
                    Rig r = new Rig(dt, n, BallType.POLLEN, dip).play(10.0);
                    assertEquals(r.toString(), n, r.out);
                    assertFalse(r.toString(), r.s.gateFault);
                }
            }
        }
    }

    @Test
    public void aStuckBeamKeepsShootingByCount() {
        each((dt, type, dip) -> {
            for (int n = 1; n <= 4; n++) {
                Rig r = new Rig(dt, n, type, dip);
                r.beamStuck = true;
                r.play(12.0);
                assertEquals(r.toString(), n, r.out);
                assertEquals(r.toString(), 0, r.s.heldCount);
                assertFalse(r.toString(), r.s.gateFault);
                assertTrue(r.toString(), r.s2.faulted());
                assertEquals(3, r.s2.cap(4));
                int turns = r.turns;
                r.reload(3);
                r.play(8.0);
                assertEquals(r.toString(), n + 3, r.out);
                assertEquals("no turn on the empty lane, " + r, turns + 3, r.turns);
                assertFalse(r.toString(), r.s.gateFault);
            }
        });
    }

    @Test
    public void aStuckCrankWithNoDipStillFaults() {
        each((dt, type, dip) -> {
            for (double sag : new double[] {0.0, 0.05}) {
                Rig r = new Rig(dt, 3, type, dip);
                r.crank.stuck = true;
                r.sag = sag;
                r.play(6.0);
                assertTrue(r.toString(), r.s.gateFault);
                assertEquals("faults in its first turn, " + r, 1, r.turns);
                assertEquals(r.toString(), 3, r.s.heldCount);
            }
        });
    }

    /** A dip that no ball made costs one turn; the last ball's too, although the count then says 0. */
    @Test
    public void aWrongDipHidesAStuckCrankForOneTurnOnly() {
        each((dt, type, dip) -> {
            for (int n = 1; n <= 3; n++) {
                Rig r = new Rig(dt, n, type, dip);
                r.crank.stuck = true;
                r.falseDipTurn = 1;
                r.play(8.0);
                assertTrue(r.toString(), r.s.gateFault);
                assertEquals(r.toString(), 2, r.turns);
            }
        });
    }

    /** The ball reaches the wheel only after the turn: the finger waits closed for it. */
    @Test
    public void aLateDipStillStopsTheRetry() {
        each((dt, type, dip) -> {
            Rig r = new Rig(dt, 3, type, dip);
            r.climbS = CLIMB_S + 0.05;
            r.play(8.0);
            assertEquals(r.toString(), 3, r.out);
            assertEquals(r.toString(), 3, r.turns);
            assertEquals(r.toString(), 0, r.retries);
            assertFalse(r.toString(), r.s.gateFault);
        });
    }

    /** The target falls while the robot drives in: the wheel follows it, and no ball left. */
    @Test
    public void aLoweredTargetIsNoDip() {
        for (double dt : LOOPS) {
            Rig r = new Rig(dt, 3, BallType.POLLEN, POLLEN_DIP);
            r.crank.stuck = true;
            while (!r.fire.feeding()) {
                r.loop();
            }
            r.level = 0.97;
            r.in.wheelTargetRadPerS = 0.97 * W;
            r.play(6.0);
            assertTrue(r.toString(), r.s.gateFault);
            assertEquals(r.toString(), 1, r.turns);
        }
    }
}
