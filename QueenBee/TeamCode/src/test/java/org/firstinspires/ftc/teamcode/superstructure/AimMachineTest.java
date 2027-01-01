package org.firstinspires.ftc.teamcode.superstructure;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.game.BallType;
import org.firstinspires.ftc.teamcode.shot.ShotSolution;
import org.junit.Before;
import org.junit.Test;

public class AimMachineTest {
    private AimMachine a;
    private AimMachine.In in;
    private ShotSolution sol;

    @Before
    public void setUp() {
        a = new AimMachine();
        in = new AimMachine.In();
        sol = new ShotSolution();
        sol.feasible = true;
        sol.turretRad = 0.3;
        sol.turretRateRadPerS = 0.5;
        sol.releaseTimeS = 0.1;
        sol.hoodRad = 1.0;
        sol.wheelRadPerS = 250.0;
        sol.piece = BallType.POLLEN;
        in.sol = sol;
        in.zeroValid = true;
        in.held = true;
        in.piece = BallType.POLLEN;
        in.hoodFeedbackValid = true;
    }

    private void onTarget() {
        in.turretRad = a.turretCmdRad();
        in.hoodRad = a.hoodCmdRad();
        in.wheelRadPerS = a.wheelCmdRadPerS();
    }

    @Test
    public void theLedTrackLeadsByTheRateTimesTau() {
        assertEquals(0.3 - 0.5 * 0.1, AimMachine.ledTrack(0.3, 0.5, 0.1), 1e-12);
        in.tS = 0.0;
        a.update(in);
        assertTrue(a.hasSetpoints());
        assertEquals(0.25, a.turretCmdRad(), 1e-12);
        assertEquals(0.5, a.turretRateRadPerS(), 0.0);
        assertEquals(1.0, a.hoodCmdRad(), 0.0);
        assertEquals(250.0, a.wheelCmdRadPerS(), 0.0);
    }

    @Test
    public void theLeadIsTheTimeLeftAnywhereInTheMatch() {
        in.tS = 75.0;
        sol.releaseTimeS = 75.1;
        a.update(in);
        assertEquals(0.3 - 0.5 * 0.1, a.turretCmdRad(), 1e-9);
    }

    @Test
    public void tauIsClampedAndANaNRateIsZero() {
        sol.releaseTimeS = 10.0;
        a.update(in);
        assertEquals(0.3 - 0.5 * a.maxTauS, a.turretCmdRad(), 1e-12);
        sol.turretRateRadPerS = Double.NaN;
        a.update(in);
        assertEquals(0.3, a.turretCmdRad(), 1e-12);
    }

    @Test
    public void readyNeedsEveryBandForTheHoldTime() {
        in.tS = 0.0;
        a.update(in);
        onTarget();
        a.update(in);
        assertEquals("in band, not held long enough", SuperState.Aim.TRACKING, a.state());
        in.tS = a.readyHoldS;
        a.update(in);
        assertEquals(SuperState.Aim.READY, a.state());
        assertTrue(a.ready());
        in.wheelRadPerS = a.wheelCmdRadPerS() * (1.0 - 2.0 * a.readyBandPollen);
        in.tS += 0.02;
        a.update(in);
        assertEquals(SuperState.Aim.TRACKING, a.state());
    }

    @Test
    public void nectarUsesTheWiderWheelBand() {
        in.piece = BallType.OWN_NECTAR;
        a.update(in);
        assertTrue(a.nectarBand());
        onTarget();
        in.wheelRadPerS = a.wheelCmdRadPerS() * (1.0 - 0.5 * (a.readyBandPollen + a.readyBandNectar));
        a.update(in);
        in.tS += a.readyHoldS;
        a.update(in);
        assertEquals(SuperState.Aim.READY, a.state());
    }

    @Test
    public void eachBandIsChecked() {
        a.update(in);
        onTarget();
        in.turretRad += 2.0 * a.aimTolRad;
        a.update(in);
        in.tS += a.readyHoldS;
        a.update(in);
        assertFalse("the turret is off target", a.ready());
        onTarget();
        in.hoodRad += 2.0 * a.hoodTolRad;
        a.update(in);
        assertFalse(a.hoodInBand());
        onTarget();
        in.hoodFeedbackValid = false;
        a.update(in);
        assertFalse("no hood feedback: a solved shot is never READY", a.hoodInBand());
        in.preset = true;
        a.update(in);
        assertTrue("a preset trusts the hood command", a.hoodInBand());
    }

    @Test
    public void blockedWithoutAZeroOrDuringARehome() {
        in.zeroValid = false;
        a.update(in);
        assertEquals(SuperState.Aim.BLOCKED, a.state());
        assertFalse(a.hasSetpoints());
        in.zeroValid = true;
        in.rehomeOwnsTurret = true;
        a.update(in);
        assertEquals(SuperState.Aim.BLOCKED, a.state());
    }

    @Test
    public void anInfeasibleOrNaNSolutionBlocks() {
        sol.feasible = false;
        a.update(in);
        assertEquals(SuperState.Aim.BLOCKED, a.state());
        sol.feasible = true;
        sol.hoodRad = Double.NaN;
        a.update(in);
        assertEquals(SuperState.Aim.BLOCKED, a.state());
        in.sol = null;
        a.update(in);
        assertEquals(SuperState.Aim.BLOCKED, a.state());
    }

    @Test
    public void presetsStepTheWheelAndClampAtThree() {
        in.preset = true;
        a.update(in);
        assertEquals(0.0, a.turretCmdRad(), 0.0);
        assertEquals(a.presetPollenWheel, a.wheelCmdRadPerS(), 1e-9);
        assertEquals(a.presetPollenHoodRad, a.hoodCmdRad(), 1e-12);
        for (int k = 0; k < 5; k++) {
            in.presetStep = 1;
            a.update(in);
        }
        in.presetStep = 0;
        assertEquals(AimMachine.PRESET_STEPS, a.presetIndex());
        assertEquals(a.presetPollenWheel * (1.0 + a.presetStepFrac * 3), a.wheelCmdRadPerS(), 1e-9);
        in.presetReset = true;
        a.update(in);
        assertEquals(0, a.presetIndex());
        in.presetReset = false;
        in.piece = BallType.OWN_NECTAR;
        a.update(in);
        assertEquals(a.presetNectarWheel, a.wheelCmdRadPerS(), 1e-9);
    }

    @Test
    public void stowsAfterTheStowDelay() {
        in.tS = 0.0;
        a.update(in);
        in.held = false;
        in.tS = a.stowDelayS * 0.5;
        a.update(in);
        assertEquals(SuperState.Aim.TRACKING, a.state());
        assertTrue("the last setpoints stay inside the delay", a.hasSetpoints());
        in.tS = a.stowDelayS;
        a.update(in);
        assertEquals(SuperState.Aim.STOWED, a.state());
        assertFalse(a.hasSetpoints());
        a.reset();
        assertEquals(SuperState.Aim.STOWED, a.state());
    }

    @Test
    public void aWheelBackAtSpeedIsReadyAtOnce() {
        a.update(in);
        onTarget();
        a.update(in);
        in.tS = a.readyHoldS;
        in.wheelRadPerS = a.wheelCmdRadPerS() * 0.95;
        a.update(in);
        assertFalse("the last ball slowed the wheel", a.ready());
        in.tS += 0.01;
        onTarget();
        a.update(in);
        assertTrue("the servos never left their bands", a.ready());
    }

    @Test
    public void withNoShotTheWheelKeepsSpinningAndTheTurretFacesTheHive() {
        in.track = true;
        sol.feasible = false;
        sol.trackRad = -0.7;
        a.update(in);
        assertEquals(SuperState.Aim.BLOCKED, a.state());
        assertFalse(a.hasSetpoints());
        assertTrue(a.hasShooterSetpoints());
        assertEquals(250.0, a.wheelCmdRadPerS(), 0.0);
        assertTrue(a.hasTurretSetpoint());
        assertEquals(-0.7, a.turretCmdRad(), 0.0);
        in.held = false;
        a.update(in);
        assertFalse("empty: the wheel may stop", a.hasShooterSetpoints() && !a.hasSetpoints());
    }

    @Test
    public void tooFastForAShotFacesTheHiveAndSlowEnoughLeads() {
        in.track = true;
        sol.trackRad = 0.9;
        in.robotSpeedMps = 2.0 * a.maxShotSpeedMps;
        a.update(in);
        assertEquals(0.9, a.turretCmdRad(), 0.0);
        in.robotSpeedMps = 0.5 * a.maxShotSpeedMps;
        a.update(in);
        assertEquals(0.25, a.turretCmdRad(), 1e-12);
    }

    /** On the way, the wheels and the hood already run for the spot ahead; from a place that can shoot, for the shot from here. */
    @Test
    public void onTheWayTheWheelsAndTheHoodAreSetForTheSpotAhead() {
        in.ahead = new ShotSolution();
        in.ahead.feasible = true;
        in.ahead.hoodRad = 0.8;
        in.ahead.wheelRadPerS = 310.0;
        sol.feasible = false;
        a.update(in);
        assertEquals(310.0, a.wheelCmdRadPerS(), 0.0);
        assertEquals(0.8, a.hoodCmdRad(), 0.0);
        assertFalse("no shot from here", a.ready());
        sol.feasible = true;
        in.robotSpeedMps = 0.0;
        a.update(in);
        assertEquals(250.0, a.wheelCmdRadPerS(), 0.0);
        in.robotSpeedMps = 10.0;
        a.update(in);
        assertEquals("too fast to shoot from here", 310.0, a.wheelCmdRadPerS(), 0.0);
        in.ahead.feasible = false;
        a.update(in);
        assertEquals(250.0, a.wheelCmdRadPerS(), 0.0);
    }

    /** The stop-to-first-shot delay: at the stop the turret is already there, and hood and wheel never left their values. */
    @Test
    public void throughTheBrakingItAimsForTheStop() {
        ShotSolution stop = new ShotSolution();
        stop.feasible = true;
        stop.turretRad = 1.0;
        stop.hoodRad = 1.2;
        stop.wheelRadPerS = 195.0;
        stop.releaseTimeS = Double.NaN;
        in.ahead = stop;
        in.aheadTurnRad = 0.0;
        in.track = true;
        in.omegaRadPerS = 0.0;
        in.stopping = true;
        sol.trackRad = 0.6;
        sol.turretRateRadPerS = 0.0;
        double turret = 0.6;
        double stopS = Double.NaN;
        double onTargetS = Double.NaN;
        for (int i = 0; i < 100; i++) {
            in.tS = 0.02 * i;
            double v = Math.max(0.0, 1.2 - 2.0 * in.tS);
            in.robotSpeedMps = v;
            sol.turretRad = 1.0 + 0.7 * v; // the lead for the speed it still has
            sol.hoodRad = 1.2 - 0.2 * v;
            sol.wheelRadPerS = 195.0 + 20.0 * v;
            in.turretRad = turret;
            a.update(in);
            turret += Math.max(-0.1, Math.min(0.1, a.turretCmdRad() - turret)); // 5 rad/s
            if (v == 0.0 && Double.isNaN(stopS)) {
                stopS = in.tS;
            }
            if (Math.abs(turret - 1.0) > 0.02) {
                onTargetS = Double.NaN;
            } else if (Double.isNaN(onTargetS)) {
                onTargetS = in.tS;
            }
            assertEquals(1.2, a.hoodCmdRad(), 0.01);
            assertEquals(195.0, a.wheelCmdRadPerS(), 0.7);
            if (i == 55) { // a ball let go at 0.1 m/s was judged on the moving shot: nothing may turn away from it
                in.feeding = true;
                a.update(in);
                assertEquals(sol.turretRad, a.turretCmdRad(), 1e-6);
                in.feeding = false;
            }
        }
        assertTrue("on target " + (onTargetS - stopS) + " s after the stop", onTargetS <= stopS);
    }

    @Test
    public void aSlowRollAimsWithTheLead() {
        ShotSolution stop = new ShotSolution();
        stop.feasible = true;
        stop.turretRad = 1.0;
        stop.hoodRad = 1.2;
        stop.wheelRadPerS = 195.0;
        in.ahead = stop;
        in.aheadTurnRad = 0.0;
        in.track = true;
        in.robotSpeedMps = 0.35;
        a.update(in);
        assertEquals(0.25, a.turretCmdRad(), 1e-12);
    }

    @Test
    public void withABallAboardTheWheelNeverRunsDown() {
        a.update(in);
        sol.clear();
        in.tS = 1.0;
        a.update(in);
        assertTrue(a.hasShooterSetpoints());
        assertEquals(250.0, a.wheelCmdRadPerS(), 0.0);
        in.held = false;
        in.tS = 5.0;
        a.update(in);
        assertFalse(a.hasShooterSetpoints());
    }
}
