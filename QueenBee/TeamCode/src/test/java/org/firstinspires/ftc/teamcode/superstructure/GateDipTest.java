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
        /** The next ball waits behind the pads, off S2, until the gate says it is closed. */
        boolean behindPads;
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
            rate(1.0);
            lane = balls;
            index.reset(s);
            ix.rollerTicks = 0.0;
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

        /** The true crank rate over the code's. */
        void rate(double k) {
            crank.rateFactor = k * 2.0 * Math.PI * fire.gate.rateTurnsPerS / GateCrankTruth.FULL_RATE_RAD_PER_S;
        }

        void plant() {
            boolean closed = !crank.open();
            crank.step(fire.gate.power(), STEP);
            if (closed && crank.open() && lane > 0 && !behindPads) {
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
            behindPads &= !fire.gate.closed();
            assertFalse("closed, with the finger open at " + Math.toDegrees(crank.phaseRad()) + ", " + this,
                    !crank.stuck && fire.gate.closed() && crank.open());
            for (double end = t + dt - 1e-9; t < end;) {
                plant();
            }
            speed.add(t, Math.floor(angle * Shooter.MAIN_COUNTS_PER_RAD));
            s.clearEvents();
            // the lane turned back takes the balls off S2, and no edge is reported for it
            boolean back = fire.gate.indexerOverride() < 0.0;
            boolean now = beamStuck || lane > 0 && !back && !behindPads;
            ix.s2Rising = now && !beam;
            ix.s2Falling = beam && !now && !back;
            ix.s2Blocked = now;
            beam = now;
            ix.tS = t;
            ix.rollerTicks += index.indexerPower() * index.laneFreeTicksPerS * dt;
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

    /**
     * Each dip sets the phase, so the finger is shut whenever the gate says so, turn after turn. The rate holds from 0.85
     * to 1.05 of the code's: at 0.8 and 1.2 some turns end with it open, so step 15 of ROBOT-TESTS.md stops there.
     */
    @Test
    public void theFingerIsShutAtEveryRateReleaseAndClimb() {
        for (double rate : new double[] {0.85, 0.9, 1.0, 1.05}) {
            for (double releaseDeg : new double[] {110.0, 120.0, 130.0}) {
                for (double climbS : new double[] {0.05, 0.08, 0.11}) {
                    for (boolean stuck : new boolean[] {false, true}) {
                        each((dt, type, dip) -> {
                            Rig r = new Rig(dt, 3, type, dip);
                            r.rate(rate);
                            r.crank.releaseRad = Math.toRadians(releaseDeg);
                            r.climbS = climbS;
                            r.beamStuck = stuck;
                            r.play(5.0);
                            r.reload(3);
                            r.play(5.0);
                            String at = "rate " + rate + " release " + releaseDeg + " climb " + climbS + ", " + r;
                            assertEquals(at, 6, r.out);
                            // the one more turn shows that the blocked beam has no ball
                            assertEquals(at, stuck ? 7 : 6, r.turns);
                            assertFalse(at, r.s.gateFault);
                        });
                    }
                }
            }
        }
    }

    private static Rig faultedBeam(double dt, int balls, BallType type, double dip) {
        Rig r = new Rig(dt, balls, type, dip);
        r.beamStuck = true;
        r.s2.stuckBlocked();
        return r;
    }

    @Test
    public void withAFaultedBeamAStuckCrankStopsAndTheDriverCanTryAgain() {
        each((dt, type, dip) -> {
            Rig r = faultedBeam(dt, 3, type, dip);
            r.crank.stuck = true;
            r.play(10.0);
            assertTrue(r.toString(), r.s.gateFault);
            assertEquals(r.toString(), r.fire.noDipTurns, r.turns);
            r.fire.clearFaultByDriver(r.s);
            assertFalse(r.toString(), r.s.gateFault);
            r.play(10.0);
            assertTrue("still stuck, " + r, r.s.gateFault);
            assertEquals(r.toString(), 2 * r.fire.noDipTurns, r.turns);
            r.crank.stuck = false;
            r.fire.clearFaultByDriver(r.s);
            r.play(10.0);
            assertEquals(r.toString(), 3, r.out);
            assertFalse(r.toString(), r.s.gateFault);
        });
    }

    /** Held open, then the driver's press: the gate is not closed until a turn has ended, and that turn can start. */
    @Test
    public void aClearedFaultIsNotAClosedGate() {
        each((dt, type, dip) -> {
            for (boolean faultedBeam : new boolean[] {false, true}) {
                Rig r = new Rig(dt, 3, type, dip);
                r.beamStuck = true;
                if (faultedBeam) {
                    r.s2.stuckBlocked();
                }
                r.crank.angleRad = Math.PI;
                r.crank.stuck = true;
                r.play(10.0);
                assertTrue(r.toString(), r.s.gateFault);
                r.in.fireAsked = false;
                r.fire.clearFaultByDriver(r.s);
                for (double end = r.t + 1.0; r.t < end;) {
                    assertFalse("idle, " + r, r.fire.gate.closed());
                    r.loop();
                }
                int turns = r.turns;
                r.in.fireAsked = true;
                for (double end = r.t + 1.0; r.t < end && !r.fire.feeding();) {
                    assertFalse("before the turn, " + r, r.fire.gate.closed());
                    r.loop();
                }
                assertEquals("the turn starts, " + r, turns + 1, r.turns);
                while (r.fire.gate.state() != GateCrank.State.IDLE && r.fire.gate.state() != GateCrank.State.FAULT) {
                    assertFalse("in the turn, " + r, r.fire.gate.closed());
                    r.loop();
                }
                assertEquals(r.toString(), !r.fire.gate.faulted(), r.fire.gate.closed());
            }
        });
    }

    /** The held gate let its ball out, and the closed pads keep the next one off S2: the turn still starts. */
    @Test
    public void afterAClearedFaultTheBallBehindThePadsStillGoes() {
        each((dt, type, dip) -> {
            Rig r = new Rig(dt, 3, type, dip);
            r.crank.stuck = true;
            r.play(6.0);
            assertTrue(r.toString(), r.s.gateFault);
            r.crank.stuck = false;
            r.behindPads = true;
            r.fire.clearFaultByDriver(r.s);
            r.play(15.0);
            assertEquals(r.toString(), 3, r.out);
            assertTrue(r.toString(), r.fire.gate.closed());
        });
    }

    @Test
    public void withAFaultedBeamAWorkingGateKeepsShooting() {
        each((dt, type, dip) -> {
            Rig r = faultedBeam(dt, 3, type, dip);
            for (int load = 1; load <= 4; load++) {
                r.play(6.0);
                assertEquals(r.toString(), 3 * load, r.out);
                assertFalse(r.toString(), r.s.gateFault);
                r.reload(3);
            }
        });
    }

    /** Self-driving, a beam that shows nothing ends the false count; for a driver the lane and the gate look the same. */
    @Test
    public void withAFaultedBeamAnEmptyLaneStopsToo() {
        for (double dt : LOOPS) {
            for (boolean self : new boolean[] {true, false}) {
                Rig r = faultedBeam(dt, 2, BallType.POLLEN, POLLEN_DIP);
                r.beamStuck = false;
                r.lane = 0;
                r.ix.indexerOk = true;
                r.ix.selfDriving = self;
                r.play(12.0);
                assertEquals(r.toString(), r.fire.noDipTurns, r.turns);
                assertEquals(r.toString(), self ? 0 : 2, r.s.heldCount);
                assertEquals(r.toString(), !self, r.s.gateFault);
            }
        }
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
