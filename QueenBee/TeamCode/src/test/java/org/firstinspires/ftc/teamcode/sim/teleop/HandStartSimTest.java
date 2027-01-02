package org.firstinspires.ftc.teamcode.sim.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.core.KineticPort;
import org.firstinspires.ftc.teamcode.sim.Scenarios;
import org.junit.Rule;
import org.junit.Test;
import org.junit.rules.ExternalResource;

/** The team sets the turret on the +200 deg stop: the zero the robot then holds is the turret's true angle. */
public class HandStartSimTest {
    @Rule
    public final ExternalResource calibration = SimCalibration.rule();

    @Test
    public void theHandStartGivesTheTrueAngle() {
        TeleOpRun run = Scenarios.teleop("hand-start", 5101L, Scenarios.teleopOptions(5101L),
                DriverPolicy.idle("AUTO_SCORE", 4), false, 4, KineticPort.NONE);
        RobotState s = run.runner.robot.state();
        assertEquals(200.0, Math.toDegrees(run.world.turretRad()), 0.1);
        run.init(Scenarios.TELEOP_INIT_S);
        run.start();
        double[] worstDeg = {0.0};
        run.perLoop(() -> {
            double believed = s.sup.turretZeroRad
                    + run.runner.robot.inputs().turret.rawCounts / QbConfig.Turret.COUNTS_PER_RAD;
            worstDeg[0] = Math.max(worstDeg[0], Math.abs(Math.toDegrees(believed - run.world.turretRad())));
        });
        run.play(6.0);
        assertTrue(s.sup.turretZeroValid);
        assertTrue("the turret never left the stop", run.world.turretRad() < Math.toRadians(190.0));
        // a reading lags the truth by up to a loop while the turret turns; a mixed-up stop is 400 deg
        assertTrue("zero wrong by " + worstDeg[0], worstDeg[0] < 10.0);
    }
}
