package org.firstinspires.ftc.teamcode.kinetic;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNotSame;
import static org.junit.Assert.assertSame;

import com.kinetic.KineticMechanismControl;

import org.firstinspires.ftc.teamcode.core.CountingKineticPort;
import org.firstinspires.ftc.teamcode.core.KineticPort;
import org.firstinspires.ftc.teamcode.sim.SimKineticPort;
import org.junit.Test;

/**
 * The mechanism-controller factory on {@link KineticPort} (M5-PLAN.md G22; KINETIC-PLAN.md 11.1): the live port returns
 * Kinetic's cached controller per name (the app's mechanism and tuning pages find it), every other port a plain one with
 * the same name and type, and none returns null.
 */
public class KineticPortMechanismTest {

    @Test
    public void livePortReturnsKineticsCachedControllerPerName() {
        KineticPortLive live = new KineticPortLive();
        KineticMechanismControl a = live.mechanismControl("QbTestLift", KineticMechanismControl.Type.LIFT);
        KineticMechanismControl b = live.mechanismControl("QbTestLift", KineticMechanismControl.Type.LIFT);
        assertNotNull(a);
        assertSame("cached per name, so subsystems and the app share one controller", a, b);
        assertEquals("QbTestLift", a.name());
        assertEquals(KineticMechanismControl.Type.LIFT, a.type());
    }

    @Test
    public void noneGivesAPlainControllerEachCall() {
        KineticMechanismControl a = KineticPort.NONE.mechanismControl("QbTestTurret", KineticMechanismControl.Type.TURRET);
        KineticMechanismControl b = KineticPort.NONE.mechanismControl("QbTestTurret", KineticMechanismControl.Type.TURRET);
        assertNotNull(a);
        assertNotSame("not registered: no shared state between plain controllers", a, b);
        assertEquals(KineticMechanismControl.Type.TURRET, a.type());
    }

    @Test
    public void countingPortCountsAndReturnsPlainControllers() {
        CountingKineticPort port = new CountingKineticPort();
        KineticMechanismControl c = port.mechanismControl("QbTestFlywheel", KineticMechanismControl.Type.FLYWHEEL);
        assertNotNull(c);
        assertEquals("QbTestFlywheel", c.name());
        assertEquals(KineticMechanismControl.Type.FLYWHEEL, c.type());
        assertEquals(1, port.mechanismControls);
        assertEquals("mechanismControl QbTestFlywheel", port.calls.get(port.calls.size() - 1));
    }

    @Test
    public void simPortCountsAndReturnsPlainControllers() {
        SimKineticPort port = new SimKineticPort();
        KineticMechanismControl c = port.mechanismControl("QbTestRoller", KineticMechanismControl.Type.ROLLER);
        assertNotNull(c);
        assertEquals(KineticMechanismControl.Type.ROLLER, c.type());
        assertEquals(1L, port.mechanismControlCalls);
    }

    @Test
    public void plainControllerRunsTheSameMathAsTheLiveOne() {
        KineticMechanismControl live = new KineticPortLive()
                .mechanismControl("QbTestArmLive", KineticMechanismControl.Type.ARM).maxPower(0.5);
        KineticMechanismControl plain = KineticPort.NONE
                .mechanismControl("QbTestArmPlain", KineticMechanismControl.Type.ARM).maxPower(0.5);
        live.useGains(plain.gains());
        live.power(0.3);
        plain.power(0.3);
        assertEquals(live.update(0, 0, 12.0, 0.02), plain.update(0, 0, 12.0, 0.02), 1e-12);
    }
}
