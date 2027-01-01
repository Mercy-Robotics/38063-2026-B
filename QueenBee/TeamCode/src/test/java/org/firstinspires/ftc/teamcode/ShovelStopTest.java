package org.firstinspires.ftc.teamcode;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.Bindings;
import org.firstinspires.ftc.teamcode.config.QbTuning;
import org.firstinspires.ftc.teamcode.config.TuningShadow;
import org.firstinspires.ftc.teamcode.config.TuningSnapshot;
import org.firstinspires.ftc.teamcode.core.HealthReport;
import org.firstinspires.ftc.teamcode.core.KineticPort;
import org.firstinspires.ftc.teamcode.core.TestClock;
import org.firstinspires.ftc.teamcode.io.FakeParts;
import org.firstinspires.ftc.teamcode.io.HubInputs;
import org.firstinspires.ftc.teamcode.io.MatchInputs;
import org.firstinspires.ftc.teamcode.superstructure.Superstructure;
import org.firstinspires.ftc.teamcode.subsystems.Shovel;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

/** The Driver Station STOP, all the way to the shovel's IO. */
public class ShovelStopTest {
    private static final double V_STOW = 0.5;
    private static final double V_INSERT = 2.5;
    /** Halfway down the swing. */
    private static final double MID_ALPHA_DEG = 90.0;

    private final TuningSnapshot saved = TuningSnapshot.take();
    private final FakeParts parts = new FakeParts();
    private final TestClock clock = new TestClock();
    private Robot r;

    @Before
    public void measured() {
        QbTuning.Shovel.STOW_SERVO_POS = 0.93;
        QbTuning.Shovel.FB_V_AT_STOW = V_STOW;
        QbTuning.Shovel.FB_V_AT_INSERT = V_INSERT;
    }

    @After
    public void restore() {
        saved.restore();
        TuningShadow.bump();
    }

    private void loops(int n) {
        for (int i = 0; i < n; i++) {
            clock.advanceMs(20);
            r.update();
        }
    }

    /** START with the bail halfway: it moves. Then STOP. */
    private Shovel startThenStop() {
        TuningShadow.bump();
        parts.script.hub.ehLink = HubInputs.Link.LINK_OK;
        parts.script.hub.ehBulkOk = true;
        parts.script.hub.chBulkOk = true;
        parts.script.hub.batteryV = 12.0;
        parts.script.turret.connected = true;
        parts.script.lift.connected = true;
        parts.script.shovel.connected = true;
        parts.script.match.opModeKind = MatchInputs.Kind.TELEOP;
        parts.script.match.phase = MatchInputs.Phase.INIT;
        parts.script.match.started = false;
        r = RobotFactory.teleop(parts, clock, KineticPort.NONE, Bindings.OpMode.QB_TELEOP, null);
        Superstructure sup = (Superstructure) r.hooks().superstructure;
        Shovel map = sup.shovel.shovel;
        parts.script.shovel.feedbackV[0] =
                V_STOW + map.servoDegFor(MID_ALPHA_DEG) / map.insertServoDeg() * (V_INSERT - V_STOW);
        loops(3);
        sup.zero.confirmAtStop(0);
        sup.lift.setZero(0);
        parts.script.match.phase = MatchInputs.Phase.RUNNING;
        parts.script.match.started = true;
        loops(5);
        parts.script.match.phase = MatchInputs.Phase.STOPPED;
        return map;
    }

    @Test
    public void stopHoldsAMovingBailWhereItIs() {
        Shovel map = startThenStop();
        double here = map.positionFor(map.servoDegFor(MID_ALPHA_DEG));
        assertTrue(parts.written.shovel.commanded);
        assertTrue("moving", Math.abs(parts.written.shovel.positionCmd - here) > 0.1);
        loops(1);
        assertTrue("STOP left the servo on its way to the end of the move", parts.written.shovel.commanded);
        assertTrue(parts.written.shovel.pwmEnabled);
        assertEquals(here, parts.written.shovel.positionCmd, 1e-9);
        assertEquals(0.0, parts.written.turret.power, 0.0);
        assertEquals(0.0, parts.written.lift.power, 0.0);
        assertEquals(0.0, parts.written.intake.rollerPower, 0.0);
        assertEquals(0.0, parts.written.indexer.rollerPower, 0.0);
        assertEquals(0.0, parts.written.shooter.wheelPower, 0.0);
    }

    @Test
    public void stopNeverPowersAServoThatWasNotMeasured() {
        QbTuning.Shovel.STOW_SERVO_POS = HealthReport.PLACEHOLDER_SHOVEL_STOW_SERVO_POS;
        startThenStop();
        assertFalse(parts.written.shovel.commanded);
        loops(1);
        assertFalse(parts.written.shovel.commanded);
    }

    @Test
    public void stopSendsNothingWithoutMeasuredFeedback() {
        QbTuning.Shovel.FB_V_AT_STOW = 0.0;
        QbTuning.Shovel.FB_V_AT_INSERT = 0.0;
        startThenStop();
        loops(1);
        assertFalse(parts.written.shovel.commanded);
    }
}
