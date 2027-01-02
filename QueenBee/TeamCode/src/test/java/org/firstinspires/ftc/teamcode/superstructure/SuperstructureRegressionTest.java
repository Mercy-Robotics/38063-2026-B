package org.firstinspires.ftc.teamcode.superstructure;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.shot.FireMode;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.config.QbTuning;
import org.firstinspires.ftc.teamcode.config.TuningShadow;
import org.firstinspires.ftc.teamcode.config.TuningSnapshot;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.sim.CoastingWheel;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Shovel;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.teleop.TeleOpMode;
import org.firstinspires.ftc.teamcode.telemetry.DsScreen;
import org.junit.Test;

public class SuperstructureRegressionTest {
    @Test
    public void aCarriedZeroAwayFromTheStopIsPublishedInInit() {
        SuperRig r = new SuperRig();
        r.in.match.turretCarryValid = true;
        r.in.match.turretCarryOffsetCounts = 0.0;
        r.in.match.turretCarryRaw = 0;
        r.loop(); // a carried zero with the turret at 0 deg, far from the stop
        assertTrue((r.s().rumbleFlags & SuperState.RUMBLE_TURRET_KEPT) != 0);
    }

    private static final double DT = 0.02;

    /** START in MANUAL with no count entered: the wheel waits for a counted ball or an asked shot. */
    /** An OpMode that ends in a turn: the next one pushes no ball at the gate until the driver has looked. */
    /** The gate's servo turns on through a slow loop: the finger still ends shut. */
    @Test
    public void aSlowLoopDoesNotCarryTheFingerPastClosed() {
        SuperRig r = new SuperRig();
        r.startTeleOp();
        r.loop();
        GateCrank gate = r.sup.gate;
        assertTrue(gate.feed(r.ctx.tS, false));
        gate.update(r.ctx.tS, 0.0, true, false); // the ball's edge sets the phase
        double turns = gate.releasePhase;
        for (int k = 0; k < 50 && gate.state() != GateCrank.State.IDLE; k++) {
            double dt = k == 2 ? 0.12 : DT;
            turns += gate.rateTurnsPerS * gate.power() / gate.feedPower * dt; // the command held over the loop
            r.loop(dt);
        }
        assertEquals(GateCrank.State.IDLE, gate.state());
        assertEquals("one loop's travel at most", 1.0, turns, 1.05 * gate.rateTurnsPerS * DT);
    }

    /** A slow last loop: the finger is past closed by the loop's travel, and that is not "closed". */
    @Test
    public void aSlowLastLoopLeavesTheGateNotClosed() {
        GateCrank gate = new GateCrank();
        double turnS = 1.0 / gate.rateTurnsPerS;
        assertTrue(gate.feed(0.0, false));
        gate.update(0.0, 0.0, true, false); // the ball's edge sets the phase
        double last = (1.0 - gate.releasePhase) * turnS - 0.01;
        gate.update(last, last, false, false);
        gate.update(last + 0.11, 0.11, false, false);
        assertEquals(GateCrank.State.IDLE, gate.state());
        double past = 0.1 * gate.rateTurnsPerS;
        assertEquals("the overshoot is kept", past, gate.phase(), 1e-9);
        assertFalse(gate.closed());
        assertFalse(gate.mayPush());
        // the next turn runs only the rest of the way
        assertTrue(gate.feed(1.0, false));
        gate.update(1.0, (1.0 - past) * turnS + 1e-6, false, false);
        assertTrue(gate.closed());
        assertEquals(0.0, gate.phase(), 1e-5);
    }

    @Test
    public void aSlowLastLoopsGateIsTurnedHomeInTeleOp() {
        SuperRig r = new SuperRig();
        r.startTeleOp();
        r.loop();
        GateCrank gate = r.sup.fire.gate;
        assertTrue(gate.feed(r.ctx.tS, false));
        gate.update(r.ctx.tS, 0.0, true, false);
        gate.update(r.ctx.tS, (1.0 - gate.releasePhase + 0.3) / gate.rateTurnsPerS, false, false);
        assertFalse(gate.closed());
        r.req.ask(Goal.COLLECT, Requests.Source.DRIVER);
        for (int k = 0; k < 150 && !gate.closed(); k++) {
            r.loop();
            assertFalse("no fault", gate.faulted());
        }
        assertTrue(gate.closed());
    }

    @Test
    public void aGateLeftOpenIsNotClosedInTheNextOpMode() {
        SuperRig first = new SuperRig();
        SuperRig next = new SuperRig();
        first.startTeleOp();
        first.loop();
        assertTrue(first.sup.gate.feed(first.ctx.tS, false));
        first.loop();
        next.sup.reset(next.state, 0.0);
        assertFalse(next.sup.gate.closed());
        next.loop();
        DsScreen screen = new DsScreen(next.state.tuning);
        screen.in().init = true;
        screen.in().sup = next.s();
        screen.update(0.0);
        assertTrue("INIT says so", screen.text().toString().contains("Gate not closed"));
        next.startTeleOp();
        for (int i = 0; i < 30; i++) {
            next.req.clear();
            next.req.ask(Goal.COLLECT, Requests.Source.DRIVER);
            next.loop();
            assertTrue("loop " + i, next.out.indexer.rollerPower <= 0.0);
        }
        assertTrue("the driver is told", next.s().gateFault);
        next.req.clear();
        next.req.ask(Goal.EJECT_INDEXER, Requests.Source.DRIVER);
        next.loop();
        assertFalse(next.s().gateFault);
        boolean fed = false;
        for (int i = 0; i < 30; i++) {
            next.req.clear();
            next.req.ask(Goal.COLLECT, Requests.Source.DRIVER);
            next.loop();
            fed |= next.out.indexer.rollerPower > 0.0;
        }
        assertTrue("after the retry the lane feeds", fed);
        GateCrank.forgetLeftOpen();
    }

    /** A turn halted by a hub dropout after its ball left: a self-driving robot turns the finger home itself. */
    @Test
    public void aSelfDrivingRobotClosesAGateLeftPartOpen() {
        for (boolean auto : new boolean[] {true, false}) {
            TuningSnapshot saved = TuningSnapshot.take();
            SuperRig r = new SuperRig();
            QbTuning.Pit.DISABLE_TURRET = true; // the rig's turret does not move: driven, it would lose its zero
            r.state.tuning = new TuningShadow();
            r.in.match.opModeKind = auto ? MatchInputs.Kind.AUTO : MatchInputs.Kind.TELEOP;
            r.req.initConfirm = true;
            r.req.countEntry = 3;
            r.loop();
            r.req.initConfirm = false;
            r.req.countEntry = Requests.NO_COUNT_ENTRY;
            r.in.match.phase = MatchInputs.Phase.RUNNING;
            r.in.match.started = true;
            r.loop();
            GateCrank gate = r.sup.gate;
            assertTrue(gate.feed(r.ctx.tS, false));
            gate.update(r.ctx.tS, DT, true, false);
            gate.halt();
            assertFalse(gate.closed());
            double turns = gate.releasePhase;
            boolean fed = false;
            for (int i = 0; i < 100 && !fed; i++) {
                r.req.clear();
                r.req.fireMode = FireMode.HAND_SHOT; // a preset, so that the held balls spin the wheel
                if (!auto) {
                    r.req.mode = TeleOpMode.AUTONOMOUS;
                }
                r.req.ask(Goal.COLLECT, Requests.Source.DRIVER);
                r.loop();
                assertFalse(r.s().gateFault);
                assertTrue("no push while open", gate.closed() || r.out.indexer.rollerPower <= 0.0);
                if (!gate.closed()) {
                    assertEquals("the wheel is off", 0.0, r.out.shooter.wheelPower, 0.0);
                    assertTrue("slowly", gate.power() <= gate.slowPower);
                }
                turns += gate.rateTurnsPerS * gate.power() / gate.feedPower * DT;
                fed = r.out.indexer.rollerPower > 0.0;
            }
            assertTrue("shooting goes on", fed);
            assertTrue("the wheel spins again", r.out.shooter.wheelPower > 0.0);
            assertEquals(1.0, turns, gate.rateTurnsPerS * DT);
            GateCrank.forgetLeftOpen();
            saved.restore();
        }
    }

    /** The wheel coasts after it is switched off: the gate waits for it, and gives up on a speed that never falls. */
    @Test
    public void theGateIsTurnedHomeOnlyOnceTheWheelIsSlow() {
        for (boolean falls : new boolean[] {true, false}) {
            SuperRig r = new SuperRig();
            r.startTeleOp();
            r.loop();
            GateCrank gate = r.sup.fire.gate;
            assertTrue(gate.feed(r.ctx.tS, false));
            gate.update(r.ctx.tS, 0.0, true, false);
            // past closed by a slow loop: turned home in every mode
            gate.update(r.ctx.tS, (1.0 - gate.releasePhase + 0.3) / gate.rateTurnsPerS, false, false);
            CoastingWheel wheel = new CoastingWheel(195.0);
            double cps = 195.0 * Shooter.MAIN_COUNTS_PER_RAD;
            for (int k = 0; k < 1750; k++) {
                if (falls) { // the plant's own coast-down
                    wheel.step(DT);
                    r.in.shooter.wheelCounts = wheel.counts();
                    r.in.shooter.wheelCountsPerS = wheel.countsPerS();
                } else {
                    r.in.shooter.wheelCounts += cps * DT;
                    r.in.shooter.wheelCountsPerS = cps;
                }
                boolean spinning = falls && wheel.mainRadPerS() > Superstructure.CLOSE_WHEEL_RAD_PER_S;
                r.req.clear();
                r.req.ask(Goal.COLLECT, Requests.Source.DRIVER);
                r.loop();
                if (spinning) {
                    assertFalse("not while it spins", gate.closed() || gate.closing() || gate.faulted());
                }
                if (!falls) {
                    assertFalse("never with a fast wheel", gate.closing() || gate.closed());
                    assertTrue("a fault only after the coast time", !gate.faulted()
                            || k * DT > 25.0);
                }
            }
            assertEquals(falls, gate.closed());
            assertEquals("no wait without an end", !falls, gate.faulted());
        }
        GateCrank.forgetLeftOpen();
    }

    /** After the driver's retry the finger is open: nothing is pushed into a turning wheel, and none starts unasked. */
    @Test
    public void afterTheRetryThePushHasNoWheelToReach() {
        TuningSnapshot saved = TuningSnapshot.take();
        SuperRig r = new SuperRig();
        QbTuning.Pit.DISABLE_TURRET = true; // the rig's turret does not move: driven, it would lose its zero
        r.state.tuning = new TuningShadow();
        r.req.initConfirm = true;
        r.req.countEntry = 3;
        r.loop();
        r.req.initConfirm = false;
        r.req.countEntry = Requests.NO_COUNT_ENTRY;
        r.in.match.phase = MatchInputs.Phase.RUNNING;
        r.in.match.started = true;
        r.req.fireMode = FireMode.MANUAL;
        r.loop();
        r.sup.fire.gate.fault();
        r.req.ask(Goal.EJECT_INDEXER, Requests.Source.DRIVER);
        r.loop();
        assertFalse(r.sup.fire.gate.faulted());
        CoastingWheel wheel = new CoastingWheel(195.0);
        boolean pushed = false;
        for (int k = 0; k < 1300; k++) {
            wheel.step(DT);
            r.in.shooter.wheelCounts = wheel.counts();
            r.in.shooter.wheelCountsPerS = wheel.countsPerS();
            r.req.clear();
            r.req.fireMode = FireMode.MANUAL;
            r.req.ask(Goal.COLLECT, Requests.Source.DRIVER);
            r.loop();
            assertEquals("the wheel stays off", 0.0, r.out.shooter.wheelPower, 0.0);
            if (wheel.mainRadPerS() > Superstructure.CLOSE_WHEEL_RAD_PER_S || k * DT < 24.9) {
                assertTrue("no push into a coasting wheel", r.out.indexer.rollerPower <= 0.0);
            }
            pushed |= r.out.indexer.rollerPower > 0.0;
        }
        assertTrue("the driver can still push a jam through", pushed);
        // a shot asked: the wheel runs, and only the gate's own turn may push now
        r.req.clear();
        r.req.fireMode = FireMode.MANUAL;
        r.req.fireAsked = true;
        r.req.ask(Goal.MANUAL, Requests.Source.DRIVER);
        r.loop();
        assertTrue(r.out.shooter.wheelPower > 0.0);
        assertTrue(r.out.indexer.rollerPower <= 0.0);
        saved.restore();
        TuningShadow.bump();
        GateCrank.forgetLeftOpen();
    }

    @Test
    public void anUnknownCountDoesNotSpinTheWheelByItself() {
        SuperRig r = new SuperRig();
        r.req.initConfirm = true;
        r.loop();
        r.req.initConfirm = false;
        r.in.match.phase = MatchInputs.Phase.RUNNING;
        r.in.match.started = true;
        r.req.mode = TeleOpMode.MANUAL;
        for (int i = 0; i < 5; i++) { // the rig's turret does not move: a longer hold would lose its zero
            r.req.clear();
            r.req.ask(Goal.MANUAL, Requests.Source.DRIVER);
            r.loop();
            assertFalse(r.s().countKnown);
            assertEquals(0.0, r.out.shooter.wheelPower, 0.0);
        }
        r.req.fireAsked = true;
        boolean spun = false;
        for (int i = 0; i < 10; i++) {
            r.loop();
            spun |= r.out.shooter.wheelPower > 0.0;
        }
        assertTrue("an asked shot spins it", spun);
    }

    @Test
    public void anEntryResentAfterStartIsIgnored() {
        SuperRig r = new SuperRig();
        r.req.initConfirm = true;
        r.req.countEntry = 2;
        r.loop();
        assertEquals(2, r.s().heldCount);
        r.req.initConfirm = false;
        r.in.match.phase = MatchInputs.Phase.RUNNING;
        r.in.match.started = true;
        r.req.countEntry = 0; // a source that re-sends an entry in PLAY
        for (int i = 0; i < 5; i++) {
            r.loop();
        }
        assertEquals(2, r.s().heldCount);
        assertTrue(r.s().countKnown);
    }

    @Test
    public void aBeamReadingFromBeforeTheControlHubWasLostShowsNoBall() {
        SuperRig r = new SuperRig();
        r.startTeleOp();
        r.in.indexer.s2Blocked = true;
        for (int i = 0; i < 10; i++) {
            r.loop();
        }
        assertTrue(r.s().ballStaged);
        r.in.hub.chBulkOk = false; // the input keeps its last value
        r.loop();
        assertFalse(r.s().ballStaged);
        r.in.hub.chBulkOk = true;
        r.loop();
        assertTrue("read again", r.s().ballStaged);
    }

    /** The last read before the loss fell in a ball's hole: that alone must not count the ball as fired. */
    @Test
    public void aLostControlHubMakesNoBeamEdge() {
        SuperRig r = new SuperRig();
        r.startTeleOp();
        r.in.indexer.s2Blocked = true;
        for (int i = 0; i < 10; i++) {
            r.loop();
        }
        r.in.indexer.s2Blocked = false;
        r.loop();
        r.in.hub.chBulkOk = false;
        for (int i = 0; i < 10; i++) {
            r.loop();
            assertFalse(r.sup.mech.indexer.s2Falling());
        }
    }

    @Test
    public void theRightPocketIsEmptyOnlyForAnInitEntryOfZero() {
        SuperRig zero = new SuperRig();
        zero.startTeleOp(); // entry 0
        zero.loop();
        assertEquals(SuperState.Pocket.EMPTY, zero.s().pocketRight);

        SuperRig two = new SuperRig();
        two.req.initConfirm = true;
        two.req.countEntry = 2;
        two.loop();
        assertEquals(SuperState.Pocket.UNKNOWN, two.s().pocketRight);
    }

    @Test
    public void theRightPocketTurnsUnknownOnceTheIntakeRuns() {
        SuperRig r = new SuperRig();
        r.startTeleOp();
        r.loop();
        assertEquals(SuperState.Pocket.EMPTY, r.s().pocketRight);
        r.req.ask(Goal.COLLECT, Requests.Source.DRIVER);
        boolean ran = false;
        for (int i = 0; i < 30; i++) {
            r.loop();
            ran |= r.out.intake.rollerPower > 0.0;
        }
        assertTrue("the intake never ran forward", ran);
        assertEquals(SuperState.Pocket.UNKNOWN, r.s().pocketRight);
    }

    @Test
    public void aRuleStopSendsTheShovelNothingNew() {
        TuningSnapshot saved = TuningSnapshot.take();
        try {
            QbTuning.Shovel.STOW_SERVO_POS = 0.93; // a measured robot
            TuningShadow.bump();
            SuperRig r = new SuperRig();
            r.startTeleOp();
            r.loop();
            assertTrue("moving to STOW", r.out.shovel.commanded);
            r.req.ask(Goal.IDLE, Requests.Source.RULE);
            r.loop();
            assertFalse("a stop sent the shovel a move", r.out.shovel.commanded);
        } finally {
            saved.restore();
            TuningShadow.bump();
        }
    }

    /** The servo lost power between AUTO and TELEOP: the bail lies at 4 deg, and nobody confirmed the lift zero again. */
    @Test
    public void aBailThatFellBeforeTeleOpIsStowedOnceTheLiftFindsItsZero() {
        bailFell(true);
    }

    /** Two or three failed reads of 150 ms: a hub restart fits in, though the capped loop time says 0.1 or 0.15 s. */
    @Test
    public void aReadGapIsMeasuredInRealTime() {
        readGap(2);
        readGap(3);
    }

    private static void readGap(int failed) {
        SuperRig r = new SuperRig();
        r.in.turret.rawCounts = 20000;
        r.startTeleOp();
        r.loop();
        assertTrue(r.sup.zero.valid());
        r.in.turret.connected = false;
        for (int k = 0; k < failed; k++) {
            r.loop(0.15);
        }
        r.in.turret.connected = true;
        r.in.turret.rawCounts = 23000;
        r.loop();
        assertFalse(failed + " failed reads", r.sup.zero.valid());
    }

    /** The hand-off was refused too: the turret re-homes, but only after the bail is in. */
    @Test
    public void aBailThatFellIsStowedWithNoTurretZeroEither() {
        bailFell(false);
    }

    private static void bailFell(boolean turretZero) {
        TuningSnapshot saved = TuningSnapshot.take();
        try {
            QbTuning.Shovel.STOW_SERVO_POS = 0.93;
            QbTuning.Shovel.FB_V_AT_STOW = 0.5;
            QbTuning.Shovel.FB_V_AT_INSERT = 2.5;
            TuningShadow.bump();
            SuperRig r = new SuperRig();
            Shovel map = r.sup.shovel.shovel;
            r.in.lift.rawCounts = 300;
            r.startTeleOp();
            r.sup.lift.invalidate();
            if (!turretZero) {
                r.sup.zero.invalidate();
            }
            double servoDeg = map.servoDegFor(4.0);
            boolean sent = false;
            // 250 loops: with the bail out the lift now pushes down for rezeroBailPushS (3 s) before the bail may move
            for (int k = 0; k < 250; k++) {
                r.in.shovel.feedbackV[0] = 0.5 + servoDeg / map.insertServoDeg() * 2.0;
                r.loop();
                assertFalse("loop " + k + ": FAULT", r.sup.shovel.faulted());
                if (!r.sup.lift.zeroValid()) {
                    assertFalse("loop " + k + ": the bail moved with the lift height unknown", r.out.shovel.commanded);
                }
                if (r.out.shovel.commanded) {
                    sent = true;
                    double want = (r.out.shovel.positionCmd - map.stowServoPos) * map.servoDegPerUnit / map.servoSign;
                    servoDeg += Math.max(-6.0, Math.min(6.0, want - servoDeg));
                }
                r.in.turret.rawCounts += Math.round(r.out.turret.power * 300.0);
            }
            assertTrue("the lift never found its zero", r.sup.lift.zeroValid());
            assertEquals(300, r.sup.lift.zeroCounts());
            assertTrue(sent);
            assertEquals(ShovelPose.STOW, r.s().shovelPose);
            assertTrue("shots still blocked", r.sup.shovel.clearForShots());
        } finally {
            saved.restore();
            TuningShadow.bump();
        }
    }

    /** A ball or a robot holds the turret for a moment: one slow re-home proves the encoder, and the zero comes back. */
    @Test
    public void aTurretHeldForAMomentGetsItsZeroBack() {
        SuperRig r = heldTurret(TurretZero.STOP_NEG_RAD, false);
        assertFalse("no FAULT", r.sup.rehome.faulted());
        assertTrue(r.sup.zero.valid());
        assertEquals(TurretZero.Source.REHOMED, r.sup.zero.source());
        assertEquals("the same zero as before", HELD_OFFSET, r.sup.zero.offsetCounts(), 100.0);
    }

    /** It can turn a little, then meets the same obstacle: that is not the stop. */
    @Test
    public void anObstacleOnTheWayBackIsNotTakenForTheStop() {
        SuperRig r = heldTurret(Math.toRadians(-80.0), false);
        assertTrue(r.sup.rehome.faulted());
        assertFalse(r.sup.zero.valid());
        assertEquals(0.0, r.out.turret.power, 0.0);
    }

    /** An obstacle close to the stop, or a stop that is not where the old zero puts it, never moves the zero. */
    @Test
    public void anObstacleNearTheStopNeverMovesTheZero() {
        for (double shortDeg : new double[] {1.0, 1.9, 2.5, 5.0, 9.0, 12.0, 14.0, -5.0}) {
            String m = shortDeg + " deg short of the stop";
            SuperRig r = heldTurret(Math.toRadians(-200.0 + shortDeg), false);
            assertEquals(m, Math.abs(shortDeg) < 2.0, r.sup.zero.valid());
            assertEquals(m, Math.abs(shortDeg) > 2.0, r.sup.rehome.faulted());
            assertEquals(m, HELD_OFFSET, r.sup.zero.offsetCounts(), 1.0);
            assertTrue(m, highestDegOnTheWayTo190(r) < 199.0);
        }
    }

    /** The true angle's peak (deg) when the turret is sent to +190 deg with the rig's zero, at full speed. */
    private static double highestDegOnTheWayTo190(SuperRig r) {
        Turret turret = new Turret(null);
        double raw = r.in.turret.rawCounts;
        double v = 0.0;
        double peak = Double.NEGATIVE_INFINITY;
        for (int k = 0; k < 400; k++) {
            turret.hold(Math.toRadians(k < 200 ? 100.0 : 190.0)); // straight to 190 may take -170, the same way
            double p = turret.update(Math.round(raw), r.sup.zero.offsetCounts(), v, r.sup.zero.valid(), 12.0,
                    SuperRig.DT);
            v = p * QbConfig.Turret.SERVO_TOP_SPEED_RAD_PER_S * TurretZero.COUNTS_PER_RAD;
            raw += v * SuperRig.DT;
            peak = Math.max(peak, Math.toDegrees((raw - HELD_OFFSET) / TurretZero.COUNTS_PER_RAD));
        }
        if (r.sup.zero.valid()) {
            assertTrue("it never got there: " + peak, peak > 185.0);
        }
        return peak;
    }

    /** The hub resets its count to 0, which the old zero reads as -200 deg, while the turret is held at -60 deg. */
    @Test
    public void aHubResetWhileHeldIsNeverTakenForTheStop() {
        SuperRig r = heldTurret(Math.toRadians(-61.0), true);
        assertFalse(r.sup.zero.valid());
        assertTrue(r.sup.rehome.faulted());
        assertEquals(0.0, r.out.turret.power, 0.0);
    }

    private static final double HELD_OFFSET = -TurretZero.STOP_NEG_RAD * TurretZero.COUNTS_PER_RAD;

    /** The turret at -60 deg is held until the encoder looks dead, then is free down to {@code lowRad}; 20 s in all. */
    private static SuperRig heldTurret(double lowRad, boolean hubReset) {
        SuperRig r = new SuperRig();
        r.in.match.phase = MatchInputs.Phase.RUNNING;
        r.in.match.started = true;
        r.req.mode = TeleOpMode.MANUAL;
        long start = Math.round(HELD_OFFSET + Math.toRadians(-60.0) * TurretZero.COUNTS_PER_RAD);
        double low = HELD_OFFSET + lowRad * TurretZero.COUNTS_PER_RAD;
        r.sup.zero.confirmAtStop(Math.round(HELD_OFFSET + TurretZero.STOP_POS_RAD * TurretZero.COUNTS_PER_RAD));
        r.sup.zero.update(start, true, 0.0, 0.0, 1.0);
        r.in.turret.rawCounts = start;
        boolean dead = false;
        for (int k = 0; k < 1000; k++) {
            r.req.fireAsked = !dead;
            r.req.ask(dead ? Goal.IDLE : Goal.MANUAL, Requests.Source.DRIVER);
            long before = r.in.turret.rawCounts;
            r.loop();
            if (dead) {
                double next = before + r.out.turret.power * QbConfig.Turret.SERVO_TOP_SPEED_RAD_PER_S * SuperRig.DT
                        * TurretZero.COUNTS_PER_RAD;
                r.in.turret.rawCounts = Math.round(Math.max(low, Math.min(2.0 * HELD_OFFSET, next)));
            }
            r.in.turret.rawCountsPerS = (r.in.turret.rawCounts - before) / SuperRig.DT;
            if (!dead && hubReset && r.sup.zero.encoderDead()) {
                low -= r.in.turret.rawCounts;
                r.in.turret.rawCounts = 0;
            }
            dead |= r.sup.zero.encoderDead();
        }
        assertTrue("the turret was never seen as held", dead);
        return r;
    }

    /**
     * A FLOWER pull is dropped for a lift ask at several points of the swing, as the lift starts up. The lift waits for the
     * shovel and the shovel for the lift: one of them has to give, or both stay out for the rest of the match.
     */
    @Test
    public void aPullDroppedAsTheLiftStartsUpDoesNotLockTheLiftAndShovel() {
        TuningSnapshot saved = TuningSnapshot.take();
        try {
            QbTuning.Shovel.STOW_SERVO_POS = 0.93;
            QbTuning.Shovel.FB_V_AT_STOW = 0.5;
            QbTuning.Shovel.FB_V_AT_INSERT = 2.5;
            TuningShadow.bump();
            StringBuilder bad = new StringBuilder();
            double highest = 0.0;
            for (int abortAt : new int[] {1, 2, 3, 4, 5, 6, 8, 10, 14, 20}) {
                for (int upLoops : new int[] {1, 3, 8, 20}) {
                    SuperRig r = new SuperRig();
                    Shovel map = r.sup.shovel.shovel;
                    r.startTeleOp();
                    r.sup.dock.atFlowerTarget = true;
                    r.sup.dock.beyondDockM = 0.3;
                    r.req.sweepClearByDriver = true;
                    double servoDeg = map.servoDegFor(179.0);
                    int sweeping = 0;
                    int up = 0;
                    for (int k = 0; k < 500; k++) {
                        boolean pulling = sweeping <= abortAt;
                        boolean lifting = !pulling && up < upLoops;
                        r.req.ask(pulling ? Goal.FLOWER : Goal.MANUAL, Requests.Source.DRIVER);
                        r.req.shovel = pulling ? Requests.ShovelAsk.FLOWER_PULL : Requests.ShovelAsk.NONE;
                        r.req.liftUpHold = lifting;
                        up += lifting ? 1 : 0;
                        r.in.shovel.feedbackV[0] = 0.5 + servoDeg / map.insertServoDeg() * 2.0;
                        r.loop();
                        sweeping += r.s().shovel == SuperState.Shovel.SWEEP_OUT ? 1 : 0;
                        if (r.out.shovel.commanded && r.out.shovel.pwmEnabled) {
                            double want = (r.out.shovel.positionCmd - map.stowServoPos) * map.servoDegPerUnit / map.servoSign;
                            servoDeg += Math.max(-6.0, Math.min(6.0, want - servoDeg));
                        }
                        long move = Math.round(r.out.lift.power * 20.0);
                        move = Math.max(move, -r.in.lift.rawCounts); // the floor
                        r.in.lift.rawCounts += move;
                        r.in.lift.rawCountsPerS = move / SuperRig.DT;
                        r.in.turret.rawCounts += Math.round(r.out.turret.power * 300.0);
                        highest = Math.max(highest, r.s().liftM);
                    }
                    assertTrue("the pull never swung", sweeping > 0);
                    if (r.s().lift != SuperState.Lift.DOWN || r.s().shovelPose != ShovelPose.STOW || r.sup.shovel.faulted()) {
                        bad.append("abort " + abortAt + ", up " + upLoops + ": lift " + r.s().lift + " " + r.s().liftM
                                + ", shovel " + r.s().shovel + "/" + r.s().shovelPose + "; ");
                    }
                }
            }
            assertTrue("the lift never started up: " + highest, highest > 0.002);
            assertTrue(bad.toString(), bad.length() == 0);
        } finally {
            saved.restore();
            TuningShadow.bump();
        }
    }

    /** A swung-out bail allows 5 mm of lift: nothing pushes up until it is at STOW, whatever the encoder says. */
    @Test
    public void aDeadLiftEncoderNeverPushesUpUntilTheBailIsStowed() {
        for (double from : new double[] {0.0, 0.060, 0.148}) {
            for (double[] c : new double[][] {{0.02, 14}, {0.03, 14}, {0.05, 14}, {0.15, 14}, {0.02, 10}, {0.02, 9}}) {
                FallenBail b = new FallenBail(c[0], from, false, c[1], true, false);
                String at = from + " m, " + c[0] + " s, " + c[1] + " V";
                assertTrue(at + ": the bail never stowed", b.stowed);
                assertTrue(at + ": up power " + b.upBeforeStow, b.upBeforeStow <= 0.0);
                assertTrue(at + ": lift at stow " + b.heightAtStowM, b.heightAtStowM <= 0.005);
                assertFalse(at, b.r.sup.lift.zeroValid());
                assertTrue(at, b.r.sup.lift.noCounts());
            }
        }
    }

    @Test
    public void aHealthyLiftWithAFallenBailEndsWithAFinalZeroOnALowBattery() {
        for (double from : new double[] {0.0, 0.060, 0.148}) {
            FallenBail b = new FallenBail(0.02, from, true, 10.0, true, false);
            assertTrue(from + "", b.stowed);
            assertTrue(from + ": up " + b.upBeforeStow, b.upBeforeStow <= 0.0);
            assertTrue(from + "", b.r.sup.lift.zeroValid() && !b.r.sup.lift.provisional() && b.r.sup.lift.down());
            assertTrue(from + ": height " + b.r.sup.lift.heightM(), Math.abs(b.r.sup.lift.heightM()) <= 0.002);
        }
    }

    /** The shovel is in, the probe is pushing up, and the bail falls out. */
    @Test
    public void aBailThatFallsDuringTheProbeEndsTheUpwardPush() {
        LiftMachine.In in = new LiftMachine.In();
        LiftMachine m = new LiftMachine();
        SuperState s = new SuperState();
        in.started = true;
        in.upSent = true;
        for (int k = 0; k < 100 && !(m.power() > 0.0); k++) {
            in.tS = 0.02 * k;
            m.update(in, s);
        }
        assertTrue("no probe", m.power() > 0.0);
        in.shovelOut = true;
        for (int k = 0; k < 100; k++) {
            in.tS += 0.02;
            m.update(in, s);
            assertTrue("loop " + k + ": up " + m.power(), m.power() <= 0.0);
        }
    }

    /** The bail is stuck out: the zero stays provisional, so no probe, no raise, and the Driver Station says so. */
    @Test
    public void aBailThatNeverStowsGetsNoProbeAndNoRaise() {
        FallenBail b = new FallenBail(0.02, 0.0, true, 12.0, false, true);
        assertFalse(b.stowed);
        assertTrue("up " + b.upBeforeStow, b.upBeforeStow <= 0.0);
        assertTrue(b.r.sup.lift.provisional());
        assertFalse(b.r.s().liftKnown);
        assertEquals(Refusal.LIFT_SHOVEL_OUT, b.r.sup.lift.refusal());
        String line = org.firstinspires.ftc.teamcode.telemetry.DsScreen.liftLine(b.r.sup);
        assertTrue(line, line.contains("bail not at STOW"));
    }

    /** START with the bail at 4 deg and no lift zero; a lift model by power, with or without its encoder. */
    private static final class FallenBail {
        final SuperRig r;
        boolean stowed;
        double upBeforeStow;
        double heightAtStowM = Double.NaN;

        FallenBail(double dt, double fromM, boolean encoder, double batteryV, boolean bailMoves, boolean raise) {
            TuningSnapshot saved = TuningSnapshot.take();
            try {
                QbTuning.Shovel.STOW_SERVO_POS = 0.93;
                QbTuning.Shovel.FB_V_AT_STOW = 0.5;
                QbTuning.Shovel.FB_V_AT_INSERT = 2.5;
                TuningShadow.bump();
                r = new SuperRig();
                Shovel map = r.sup.shovel.shovel;
                double m = fromM;
                r.in.lift.rawCounts = encoder ? Math.round(m * QbConfig.Lift.COUNTS_PER_M) : 0;
                r.startTeleOp();
                r.sup.lift.invalidate();
                double servoDeg = map.servoDegFor(4.0);
                for (int k = 0; k < Math.round(8.0 / dt); k++) {
                    r.in.shovel.feedbackV[0] = 0.5 + servoDeg / map.insertServoDeg() * 2.0;
                    if (raise) {
                        r.req.ask(Goal.MANUAL, Requests.Source.DRIVER);
                        r.req.liftUpHold = true;
                    }
                    r.loop(dt);
                    if (!stowed && r.s().shovelPose == ShovelPose.STOW) {
                        stowed = true;
                        heightAtStowM = m;
                    }
                    if (!stowed) {
                        upBeforeStow = Math.max(upBeforeStow, r.out.lift.power);
                    }
                    if (bailMoves && r.out.shovel.commanded) {
                        double want = (r.out.shovel.positionCmd - map.stowServoPos) * map.servoDegPerUnit
                                / map.servoSign;
                        double step = 300.0 * dt;
                        servoDeg += Math.max(-step, Math.min(step, want - servoDeg));
                    }
                    double u = r.out.lift.power * batteryV / 12.0;
                    u = Math.signum(u) * Math.max(0.0, Math.abs(u) - (u > 0.0 ? 0.05 : 0.03));
                    double next = Math.max(0.0, Math.min(0.150, m + u * QbConfig.Lift.FREE_SPEED_MPS * dt));
                    // SuperRig's own lift also moves the counts in a REZERO: this model replaces it
                    r.in.lift.rawCounts = encoder ? (long) Math.floor(next * QbConfig.Lift.COUNTS_PER_M) : 0;
                    r.in.lift.rawCountsPerS = encoder ? (next - m) * QbConfig.Lift.COUNTS_PER_M / dt : 0.0;
                    m = next;
                }
            } finally {
                saved.restore();
                TuningShadow.bump();
            }
        }
    }

    /** No turret zero: the clearance clamp keeps the lift off, so a raise proves nothing about its encoder. */
    @Test
    public void aRaiseTheClampKeepsOffDoesNotDropTheLiftZero() {
        SuperRig r = new SuperRig();
        r.startTeleOp();
        r.req.mode = TeleOpMode.MANUAL;
        r.sup.zero.invalidate();
        for (int k = 0; k < 40; k++) {
            r.req.ask(Goal.MANUAL, Requests.Source.DRIVER);
            r.req.liftUpHold = true;
            r.loop();
            assertEquals(0.0, r.out.lift.power, 0.0);
        }
        assertTrue(r.sup.lift.zeroValid());
        assertFalse(r.sup.lift.noCounts());
    }

    /** With the turret zero the power is sent, and a count that never moves still drops the zero. */
    @Test
    public void aRaiseWithPowerAndNoCountsStillDropsTheLiftZero() {
        SuperRig r = new SuperRig();
        r.startTeleOp();
        r.req.mode = TeleOpMode.MANUAL;
        for (int k = 0; k < 100 && !r.sup.lift.noCounts(); k++) {
            r.req.ask(Goal.MANUAL, Requests.Source.DRIVER);
            r.req.liftUpHold = true;
            r.loop();
            // a healthy turret turns, or its zero drops and the clamp takes the lift off
            long turned = Math.round(r.out.turret.power * QbConfig.Turret.SERVO_TOP_SPEED_RAD_PER_S * SuperRig.DT
                    * TurretZero.COUNTS_PER_RAD);
            r.in.turret.rawCounts += turned;
            r.in.turret.rawCountsPerS = turned / SuperRig.DT;
        }
        assertTrue(r.sup.lift.noCounts());
    }

    /** The encoder cable comes off while the turret turns: the count freezes, and the error never shrinks. */
    @Test
    public void anUnpluggedTurretEncoderCutsThePowerForGood() {
        SuperRig r = new SuperRig();
        r.req.initConfirm = true;
        r.loop();
        r.req.initConfirm = false;
        r.sup.zero.confirmByTags(); // a proven zero: an unproven one never gets past the cap
        r.in.match.phase = MatchInputs.Phase.RUNNING;
        r.in.match.started = true;
        r.req.mode = TeleOpMode.MANUAL;
        double poweredS = 0.0;
        double onS = 0.0;
        for (int k = 0; k < 500; k++) {
            r.req.ask(Goal.MANUAL, Requests.Source.DRIVER);
            r.req.fireAsked = true;
            r.loop();
            boolean on = Math.abs(r.out.turret.power) > 0.2;
            onS = on ? onS + SuperRig.DT : 0.0;
            poweredS = Math.max(poweredS, onS);
        }
        assertTrue("the turret was never driven", poweredS > 0.1);
        assertTrue("power for " + poweredS + " s with no counts", poweredS <= 0.3);
        assertEquals(0.0, r.out.turret.power, 0.0);
        assertFalse(r.sup.zero.valid());
        assertTrue("no re-home by a dead count", r.sup.rehome.faulted());
        assertEquals(SuperState.Zero.FAULT, r.s().zero);
    }

    /** Confirmed on the wrong stop with nothing to see it: one re-home finds the stop, at the re-home's power. */
    @Test
    public void aHandZeroOnTheWrongStopIsReHomedOnce() {
        SuperRig r = new SuperRig();
        r.req.initConfirm = true;
        r.loop();
        r.req.initConfirm = false;
        r.in.match.phase = MatchInputs.Phase.RUNNING;
        r.in.match.started = true;
        r.req.mode = TeleOpMode.MANUAL;
        long stop = r.in.turret.rawCounts; // truly on the -200 deg stop
        double most = 0.0;
        for (int k = 0; k < 1000; k++) {
            r.req.ask(Goal.MANUAL, Requests.Source.DRIVER);
            r.req.fireAsked = r.sup.zero.unproven();
            long before = r.in.turret.rawCounts;
            r.loop();
            double next = before + r.out.turret.power * QbConfig.Turret.SERVO_TOP_SPEED_RAD_PER_S * SuperRig.DT
                    * TurretZero.COUNTS_PER_RAD;
            r.in.turret.rawCounts = Math.round(Math.max(stop, next));
            r.in.turret.rawCountsPerS = (r.in.turret.rawCounts - before) / SuperRig.DT;
            if (before == stop) {
                most = Math.max(most, -r.out.turret.power);
            }
        }
        assertTrue("into the stop at " + most, most <= 0.2 + 1e-9);
        assertTrue(r.sup.zero.valid());
        assertEquals(TurretZero.STOP_NEG_RAD, r.sup.zero.angleRad(stop), Math.toRadians(2.0));
        assertFalse(r.sup.rehome.faulted());
        assertTrue(r.s().turretZeroWrong);
    }

    /** AUTO's zero is looked at again, tagged there or not: 20 deg out, it is dropped and uses no re-home try. */
    @Test
    public void aCarriedZeroTwentyDegreesWrongIsDroppedInTeleOp() {
        SuperRig r = new SuperRig();
        TurretZero.Carry c = new TurretZero.Carry();
        c.valid = true;
        c.lastRaw = r.in.turret.rawCounts;
        c.offsetCounts = c.lastRaw;
        r.sup.zero.acceptHandoff(c, c.lastRaw, 0L);
        assertTrue(r.sup.zero.untagged());
        r.state.turretResidRad = Math.toRadians(20.0);
        r.loop();
        assertFalse(r.sup.zero.valid());
        assertTrue(r.s().turretZeroWrong);
        assertEquals("no failed re-home", 0, r.sup.rehome.tries());
    }

    /** Aimed at a HIVE with fresh frames showing no tag, an unjudged hand zero goes; with no frames, or a tag, never. */
    @Test
    public void aHandZeroThatSeesNothingAtItsAimIsDroppedOnce() {
        for (int view : new int[] {0, 1, -1}) {
            SuperRig r = new SuperRig();
            r.req.initConfirm = true;
            r.loop();
            r.req.initConfirm = false;
            r.in.match.phase = MatchInputs.Phase.RUNNING;
            r.in.match.started = true;
            r.req.mode = TeleOpMode.AUTO_SCORE;
            r.state.shot.feasible = true;
            r.state.shot.turretRad = TurretZero.STOP_POS_RAD - 0.3; // the turret is turned there by hand: at its aim
            for (int k = 0; k < 30; k++) {
                r.in.turret.rawCounts -= Math.round(0.01 * TurretZero.COUNTS_PER_RAD);
                r.loop();
            }
            r.state.shot.hoodRad = 1.0;
            r.state.shot.wheelRadPerS = 200.0;
            r.state.tagView = view;
            for (int k = 0; k < 250; k++) {
                r.req.ask(Goal.SCORE, Requests.Source.DRIVER);
                r.loop();
            }
            assertEquals("view " + view, view < 0, !r.sup.zero.valid());
        }
    }

    /** The same on a hand zero no tag or movement has borne out: never over the cap, and gone in about a second. */
    @Test
    public void anUnpluggedEncoderOnAnUnprovenHandZeroIsCutAtTheCap() {
        SuperRig r = new SuperRig();
        r.req.initConfirm = true;
        r.loop();
        r.req.initConfirm = false;
        r.in.match.phase = MatchInputs.Phase.RUNNING;
        r.in.match.started = true;
        r.req.mode = TeleOpMode.MANUAL;
        double poweredS = 0.0;
        double most = 0.0;
        for (int k = 0; k < 500 && r.sup.zero.valid(); k++) { // up to the drop; the re-home comes next
            r.req.ask(Goal.MANUAL, Requests.Source.DRIVER);
            r.req.fireAsked = true;
            r.loop();
            most = Math.max(most, Math.abs(r.out.turret.power));
            poweredS += Math.abs(r.out.turret.power) > 0.0 ? SuperRig.DT : 0.0;
        }
        assertTrue("the turret was never driven", poweredS > 0.5);
        assertTrue("power " + most, most <= 0.2 + 1e-9);
        assertTrue("powered for " + poweredS + " s with no counts", poweredS <= 1.2);
        assertFalse(r.sup.zero.valid());
        for (int k = 0; k < 1000; k++) { // the re-home, and whatever it sets from a dead count
            r.req.ask(Goal.MANUAL, Requests.Source.DRIVER);
            r.req.fireAsked = true;
            r.loop();
        }
        assertEquals("a dead encoder ends powerless", 0.0, r.out.turret.power, 0.0);
        assertFalse(r.sup.zero.valid());
    }

    /** The driver's reverse stalls once; let go, and COLLECT feeds again without another press. */
    @Test
    public void theIndexerFeedsAgainAfterAStalledReverseIsLetGo() {
        SuperRig r = new SuperRig();
        r.startTeleOp();
        for (int k = 0; k < 60; k++) {
            r.req.clear();
            r.req.ask(Goal.EJECT_INDEXER, Requests.Source.DRIVER);
            r.loop();
        }
        assertEquals("the driver sees it", SuperState.JamState.FAULT, r.s().jam(SuperState.JamMotor.INDEXER).state);
        boolean fed = false;
        for (int k = 0; k < 10; k++) {
            r.req.clear();
            r.req.ask(Goal.COLLECT, Requests.Source.DRIVER);
            r.loop();
            fed |= r.out.indexer.rollerPower > 0.0;
        }
        assertTrue("the indexer never fed", fed);
    }

    @Test
    public void aSlowSpinUpIsNoJam() {
        JamWatch j = new JamWatch();
        double expected = 100.0;
        double t = 0.0;
        boolean jam = false;
        // 20% at 0.25 s, 90% at 1.2 s: a heavy wheel coming up to speed
        while (t < 2.0) {
            t += DT;
            double frac = t < 0.25 ? 0.8 * t : Math.min(1.0, 0.2 + 0.7 * (t - 0.25) / 0.95);
            j.update(t, 1.0, expected, frac * expected, false, 12.0, false, frac < 0.9);
            jam |= j.result() == JamWatch.Result.JAM || j.event() == JamWatch.Event.JAM_ENC_LOW_POWER;
        }
        assertFalse("a normal spin-up was called a jam", jam);
        assertFalse(j.faulted());
    }

    @Test
    public void aStuckWheelStillJamsAfterTheSpinUpMask() {
        JamWatch j = new JamWatch();
        double t = 0.0;
        boolean jam = false;
        while (t < 3.5 && !jam) {
            t += DT;
            j.update(t, 1.0, 100.0, 0.0, false, 12.0, false, true);
            jam = j.result() == JamWatch.Result.JAM;
        }
        assertTrue("a wheel that never turns must still jam", jam);
        assertTrue("not before the spin-up mask", t > j.spinUpMaskS);
    }

    @Test
    public void aRollerStartingFromRestIsNoJam() {
        JamWatch j = new JamWatch();
        double t = 0.0;
        boolean jam = false;
        j.update(t, 0.0, 0.0, 0.0, false, 12.0, false, false);
        // the step from 0 to 1: the encoder reads 0 for the first 0.28 s (inside the 0.3 s step mask)
        while (t < 1.5) {
            t += DT;
            double speed = t < 0.28 ? 0.0 : 100.0;
            j.update(t, 1.0, 100.0, speed, false, 12.0, false, false);
            jam |= j.result() == JamWatch.Result.JAM;
        }
        assertFalse("a roller start was called a jam", jam);
    }

    @Test
    public void theDriverHoldClearsAJamFault() {
        JamWatch j = new JamWatch();
        double t = 0.0;
        while (t < 30.0 && !j.faulted()) {
            t += DT;
            j.update(t, 1.0, 100.0, 0.0, true, 12.0, false, false);
            j.apply(t, 1.0);
        }
        assertTrue(j.faulted());
        assertEquals(0.0, j.apply(t, 1.0), 0.0);
        j.clearFaultByDriver(Double.POSITIVE_INFINITY);
        assertFalse(j.faulted());
        assertEquals(JamWatch.Clear.NONE, j.clear());
        assertEquals(1.0, j.apply(t + DT, 1.0), 0.0);
    }

    @Test
    public void aDipOnlyShotTakesTheHeadOff() {
        IndexMachine m = new IndexMachine();
        SuperState s = new SuperState();
        IndexMachine.In in = new IndexMachine.In();
        m.reset(s);
        in.countEntry = 2;
        in.tS = 0.0;
        m.update(in, s);
        in.countEntry = -1;
        assertEquals(2, s.heldCount);
        in.dipShot = true;
        in.tS = DT;
        m.update(in, s);
        assertEquals(1, s.heldCount);
        assertTrue(m.ballOut());
        in.dipShot = false;
        in.tS = 2 * DT;
        m.update(in, s);
        assertEquals("one dip takes one ball", 1, s.heldCount);
    }

    /** One press, one try: holding the button through a new fault does not clear that one. */
    @Test
    public void thePressOfTheIndexerReverseClearsAGateFault() {
        SuperRig r = new SuperRig();
        r.startTeleOp();
        r.loop();
        r.sup.fire.gate.fault();
        r.loop();
        assertTrue(r.s().gateFault);
        r.req.ask(Goal.EJECT_INDEXER, Requests.Source.DRIVER);
        r.loop();
        assertFalse(r.s().gateFault);
        r.sup.fire.gate.fault();
        r.loop();
        assertTrue(r.s().gateFault);
    }

    @Test
    public void anS2FaultStagesFromTheCount() {
        IndexMachine m = new IndexMachine();
        SuperState s = new SuperState();
        IndexMachine.In in = new IndexMachine.In();
        m.reset(s);
        in.countEntry = 1;
        in.s2Fault = true;
        in.s2Blocked = false;
        m.update(in, s);
        assertTrue("a known count stages with S2 faulted", s.ballStaged);
        in.countEntry = -1;
        in.dipShot = true;
        in.tS = DT;
        m.update(in, s);
        assertEquals(0, s.heldCount);
        in.dipShot = false;
        in.tS = 2 * DT;
        m.update(in, s);
        assertFalse("an empty robot has nothing staged", s.ballStaged);
    }

    @Test
    public void aRuleStopCutsEveryMechanismWithBallsHeld() {
        SuperRig r = new SuperRig();
        r.req.initConfirm = true;
        r.req.countEntry = 2;
        r.loop();
        r.req.initConfirm = false;
        r.req.countEntry = Requests.NO_COUNT_ENTRY;
        r.in.match.phase = MatchInputs.Phase.RUNNING;
        r.in.match.started = true;
        for (int i = 0; i < 10; i++) {
            r.loop();
        }
        // 0:00.3 (G404): the TeleOp asks a RULE stop; every mechanism output is 0 at once
        r.req.ask(Goal.IDLE, Requests.Source.RULE);
        r.loop();
        assertEquals(0.0, r.out.turret.power, 0.0);
        assertEquals(0.0, r.out.shooter.wheelPower, 0.0);
        assertEquals(0.0, r.out.intake.rollerPower, 0.0);
        assertEquals(0.0, r.out.indexer.rollerPower, 0.0);
        assertEquals(0.0, r.out.lift.power, 0.0);
    }

    @Test
    public void anUnknownTurretAngleFailsTheHoodAndShovelChecksClosed() {
        ClearanceClamp c = new ClearanceClamp();
        double hood = Math.toRadians(60.0);
        assertTrue(Double.isNaN(c.clampHood(hood, hood, 0.0, Double.NaN, Double.NaN, ShovelPose.STOW)));
        assertFalse(c.shovelAllowed(ShovelPose.STOW, ShovelPose.STOW, 0.0, 0.0, Double.NaN, hood));
    }

    /** A turret with real stops and a low obstacle, re-homed after a count jump; {@code sendTo190} drives it after. */
    private static final class LostTurret {
        final SuperRig r = new SuperRig();
        final double low;
        double deg = 40.0;
        /** The counts of the true 0 deg, which the robot does not know. */
        double zeroCounts = 5000.0;
        /** The largest power that pushed on the +200 deg stop. */
        double highStopPower;
        double peakPower;

        LostTurret(double shortDeg) {
            low = -200.0 + shortDeg;
            r.in.match.phase = MatchInputs.Phase.RUNNING;
            r.in.match.started = true;
            r.sup.zero.confirmAtStop(0);
            r.req.ask(Goal.IDLE, Requests.Source.DRIVER);
            count(0.0);
            loop(); // the jump
            for (int k = 0; k < 3000 && !(r.sup.zero.valid() && !r.sup.rehome.ownsTurret()); k++) {
                loop();
            }
            assertTrue("no re-home", r.sup.zero.valid());
        }

        private void count(double rate) {
            r.in.turret.rawCounts = Math.round(zeroCounts + deg * TurretZero.COUNTS_PER_RAD * Math.PI / 180.0);
            r.in.turret.rawCountsPerS = rate * TurretZero.COUNTS_PER_RAD * Math.PI / 180.0;
        }

        void loop() {
            r.loop();
            move(r.out.turret.power);
        }

        private void move(double power) {
            double next = deg + power * QbConfig.Turret.SERVO_TOP_SPEED_DEG_PER_S * SuperRig.DT;
            if (next >= 200.0) {
                highStopPower = Math.max(highStopPower, power);
            }
            peakPower = Math.max(peakPower, power);
            next = Math.max(low, Math.min(200.0, next));
            double rate = (next - deg) / SuperRig.DT;
            deg = next;
            count(rate);
        }

        /** 12 s toward +190 deg by the robot's own zero, through 20 deg so it goes that way round. */
        void sendTo190() {
            double power = 0.0;
            for (int k = 0; k < 600; k++) {
                r.sup.mech.turret.hold(Math.toRadians(k < 300 ? 20.0 : 190.0));
                TurretZero z = r.sup.zero;
                z.update(r.in.turret.rawCounts, true, 0.0, power, SuperRig.DT);
                r.sup.mech.turret.provenRad = z.provenRad();
                power = r.sup.mech.turret.update(r.in.turret.rawCounts, z.offsetCounts(), r.in.turret.rawCountsPerS,
                        z.valid(), 12.0, SuperRig.DT);
                move(power);
            }
        }
    }

    /** The gate closes with the next shot, and a lost turret can't shoot: the re-home must not wait for the gate. */
    @Test
    public void aClearedGateFaultDoesNotHoldUpALostTurret() {
        LostTurret t = new LostTurret(0.0);
        t.r.sup.fire.gate.fault();
        t.loop();
        t.r.sup.fire.clearFaultByDriver(t.r.s());
        assertFalse(t.r.sup.gate.closed());
        t.zeroCounts += 5000.0;
        t.count(0.0);
        t.loop();
        assertFalse("the jump", t.r.sup.zero.valid());
        for (int k = 0; k < 3000 && !t.r.sup.zero.valid(); k++) {
            t.loop();
        }
        assertTrue("no re-home", t.r.sup.zero.valid());
    }

    /** Pit.DISABLE_TURRET stops a re-home too, even one already running. */
    @Test
    public void aDisabledTurretDoesNotRehome() {
        TuningSnapshot saved = TuningSnapshot.take();
        try {
            LostTurret t = new LostTurret(0.0);
            t.zeroCounts += 5000.0;
            t.count(0.0);
            for (int k = 0; k < 500 && !(t.r.sup.rehome.ownsTurret() && t.r.out.turret.power != 0.0); k++) {
                t.loop();
            }
            assertTrue("no re-home", t.r.sup.rehome.ownsTurret() && t.r.out.turret.power != 0.0);
            QbTuning.Pit.DISABLE_TURRET = true;
            t.r.state.tuning = new TuningShadow();
            for (int k = 0; k < 200; k++) {
                t.loop();
                assertEquals("loop " + k, 0.0, t.r.out.turret.power, 0.0);
            }
        } finally {
            saved.restore();
        }
    }

    @Test
    public void anObstacleTakenForTheStopNeverSlamsTheOtherStop() {
        for (double shortDeg : new double[] {12.0, 20.0, 60.0, 120.0}) {
            LostTurret t = new LostTurret(shortDeg);
            assertFalse(t.r.sup.zero.checked());
            t.sendTo190();
            assertTrue(shortDeg + " deg: it never went there", t.deg > 199.0);
            assertTrue(shortDeg + " deg: power " + t.highStopPower, t.highStopPower <= 0.2 + 1e-9);
            if (shortDeg > 30.0) { // else it stands so near its goal that it hardly pushes
                assertFalse(shortDeg + " deg: still pushing", t.r.sup.zero.valid());
            }
        }
    }

    @Test
    public void theTagsThrowOutAZeroFoundOnAnObstacle() {
        for (double shortDeg : new double[] {20.0, 60.0, 120.0}) {
            LostTurret t = new LostTurret(shortDeg);
            for (int k = 0; k < 400; k++) { // also after the 5 s of VERIFY
                t.loop();
            }
            t.r.state.turretResidRad = Math.toRadians(shortDeg);
            t.loop();
            assertFalse(shortDeg + " deg", t.r.sup.zero.valid());
            t.r.state.turretResidRad = Double.NaN;
            for (int k = 0; k < 3000 && !t.r.sup.zero.valid(); k++) {
                t.loop();
            }
            // the obstacle is still there, and the tags are seen while it backs off
            t.r.state.turretResidRad = Math.toRadians(shortDeg);
            t.loop();
            t.r.state.turretResidRad = Double.NaN;
            t.loop();
            assertFalse(shortDeg + " deg, again", t.r.sup.zero.valid());
            assertTrue(t.r.sup.rehome.faulted());
            assertEquals(0.0, t.r.out.turret.power, 0.0);
        }
    }

    @Test
    public void theTagsConfirmAGoodZeroAndGiveItFullPower() {
        LostTurret t = new LostTurret(0.0);
        t.r.state.turretResidRad = Math.toRadians(2.5);
        t.loop();
        assertTrue(t.r.sup.zero.valid());
        assertTrue(t.r.sup.zero.checked());
        t.peakPower = 0.0;
        t.sendTo190();
        assertEquals(190.0, t.deg, 1.0);
        assertEquals("never on the stop", 0.0, t.highStopPower, 0.0);
        assertTrue("full power", t.peakPower > 0.5);
    }

    /** Where the turret has already been, it turns at full power before any tag. */
    @Test
    public void anUncheckedZeroKeepsFullPowerInTheProvenRange() {
        LostTurret t = new LostTurret(0.0);
        t.peakPower = 0.0;
        t.sendTo190();
        assertEquals("slower, but it gets there", 190.0, t.deg, 1.0);
        assertTrue("full power", t.peakPower > 0.5);
    }
}
