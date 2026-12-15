package org.firstinspires.ftc.teamcode.superstructure;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.util.Random;

import org.firstinspires.ftc.teamcode.io.HubInputs;
import org.firstinspires.ftc.teamcode.io.Inputs;
import org.firstinspires.ftc.teamcode.io.Outputs;
import org.junit.Test;

/**
 * DegradedModes (M5-PLAN.md 1.1 SUPER row; ARCHITECTURE.md 7.1, 13): each of the 16 IOs missing in turn, 1,000 loops
 * of seeded random goals: the robot keeps running, a goal the missing device needs is never taken and its refusal is
 * named, every output stays finite and inside its range, IDLE is always allowed. FATAL allows only IDLE; the pit
 * switches refuse with PIT_DISABLED.
 */
public class DegradedModesTest {
    private static final Goal[] GOALS = Goal.values();

    @Test
    public void thereAreSixteenDevices() {
        assertEquals(16, DegradedModes.Device.values().length);
    }

    @Test
    public void eachMissingDeviceBlocksOnlyItsGoalsWithANamedRefusal() {
        for (DegradedModes.Device d : DegradedModes.Device.values()) {
            DegradedModes m = new DegradedModes();
            Inputs in = connected();
            m.setInitMissing(d, true);
            m.update(in, false);
            assertTrue(d.name(), m.off(d));
            assertTrue(d + ": IDLE is always allowed", m.allowed(Goal.IDLE));
            for (Goal g : GOALS) {
                boolean blocked = (DegradedModes.blocks(d) & (1 << g.ordinal())) != 0;
                assertEquals(d + " " + g, !blocked, m.allowed(g));
                Refusal r = m.why(g);
                if (blocked) {
                    assertTrue(d + " " + g, r == Refusal.DEVICE_MISSING || r == Refusal.EH_LOST);
                } else {
                    assertEquals(Refusal.NONE, r);
                }
            }
            m.setInitMissing(d, false);
            m.update(in, false);
            assertEquals(d.name(), 0, m.mask());
        }
    }

    @Test
    public void anEhLossRefusesWithEhLost() {
        DegradedModes m = new DegradedModes();
        m.update(connected(), true);
        assertFalse(m.allowed(Goal.COLLECT));
        assertEquals(Refusal.EH_LOST, m.why(Goal.SCORE));
        assertTrue(m.allowed(Goal.PARK));
    }

    @Test
    public void fatalAllowsOnlyIdle() {
        DegradedModes m = new DegradedModes();
        m.setFatal(true);
        m.update(connected(), false);
        for (Goal g : GOALS) {
            assertEquals(g.name(), g == Goal.IDLE, m.allowed(g));
        }
        assertEquals(Refusal.DEVICE_MISSING, m.why(Goal.SCORE));
        assertEquals(1 << Goal.IDLE.ordinal(), m.allowedMask());
    }

    @Test
    public void pitSwitchesRefuseWithPitDisabled() {
        DegradedModes m = new DegradedModes();
        m.disableShovel = true;
        m.update(connected(), false);
        assertEquals(Refusal.PIT_DISABLED, m.why(Goal.FLOWER));
        assertTrue(m.allowed(Goal.SCORE));
        m.disableShovel = false;
        m.disableHood = true;
        m.update(connected(), false);
        assertEquals(Refusal.PIT_DISABLED, m.why(Goal.SCORE));
        m.disableHood = false;
        m.disableTurret = true;
        m.update(connected(), false);
        assertTrue(m.off(DegradedModes.Device.TURRET));
        assertEquals(Refusal.PIT_DISABLED, m.why(Goal.SCORE));
    }

    @Test
    public void aNullGoalIsNotAllowed() {
        DegradedModes m = new DegradedModes();
        m.update(connected(), false);
        assertFalse(m.allowed(null));
    }

    @Test
    public void sixteenIosMissingInTurnForAThousandLoops() {
        for (DegradedModes.Device d : DegradedModes.Device.values()) {
            SuperRig r = new SuperRig();
            r.startTeleOp();
            Random rnd = new Random(0xD06 + d.ordinal());
            for (int k = 0; k < 1000; k++) {
                disconnect(r, d);
                r.req.clear();
                Goal ask = GOALS[rnd.nextInt(GOALS.length)];
                r.req.ask(ask, Requests.Source.DRIVER);
                r.req.fireAsked = rnd.nextInt(4) == 0;
                r.loop();
                Goal taken = r.s().goal;
                assertTrue(d + " loop " + k + " took " + taken,
                        (DegradedModes.blocks(d) & (1 << taken.ordinal())) == 0 || taken == Goal.IDLE);
                if ((DegradedModes.blocks(d) & (1 << ask.ordinal())) != 0 && ask != Goal.IDLE) {
                    assertTrue(d + " " + ask + " refusal named", r.s().refusal[ask.ordinal()] != Refusal.NONE);
                }
                assertSane(d + " loop " + k, r.out);
            }
        }
    }

    private static void disconnect(SuperRig r, DegradedModes.Device d) {
        Inputs in = r.in;
        switch (d) {
            case HUB:
                in.hub.ehLink = HubInputs.Link.QUARANTINE;
                in.hub.ehBulkOk = false;
                break;
            case DRIVE:
                in.drive.connected = false;
                break;
            case ODOMETRY:
                in.odometry.connected = false;
                break;
            case IMU:
                in.imu.connected = false;
                break;
            case TURRET:
                in.turret.connected = false;
                break;
            case SHOOTER:
                in.shooter.connected = false;
                break;
            case LIFT:
                in.lift.connected = false;
                break;
            case INDEXER:
                in.indexer.connected = false;
                break;
            case INTAKE:
                in.intake.connected = false;
                break;
            case SHOVEL:
                in.shovel.connected = false;
                break;
            case WALLS:
                in.walls.connected[0] = false;
                in.walls.connected[1] = false;
                break;
            case LIMELIGHT:
                in.limelight.connected = false;
                break;
            case WEBCAM:
                in.webcam.connected = false;
                break;
            case LED:
                in.led.connected = false;
                break;
            case GAMEPAD:
                in.gamepad.connected[0] = false;
                break;
            default:
                r.sup.degraded.setInitMissing(d, true);
                break;
        }
    }

    static void assertSane(String where, Outputs o) {
        unit(where + " turret", o.turret.power);
        unit(where + " wheel", o.shooter.wheelPower);
        unit(where + " lift", o.lift.power);
        unit(where + " indexer", o.indexer.rollerPower);
        unit(where + " gate", o.indexer.gatePower);
        unit(where + " intake", o.intake.rollerPower);
        assertTrue(where + " hood", !Double.isNaN(o.shooter.hoodPos) && o.shooter.hoodPos >= 0.0
                && o.shooter.hoodPos <= 1.0);
        assertFalse(where + " shovel", Double.isInfinite(o.shovel.positionCmd));
    }

    private static void unit(String what, double p) {
        assertFalse(what + " NaN", Double.isNaN(p));
        assertTrue(what + " " + p, Math.abs(p) <= 1.0 + 1e-9);
    }

    private static Inputs connected() {
        SuperRig r = new SuperRig();
        return r.in;
    }
}
