package org.firstinspires.ftc.teamcode.sim.autonomy;

import static org.junit.Assert.assertEquals;

import org.firstinspires.ftc.teamcode.core.KineticPort;
import org.firstinspires.ftc.teamcode.sim.ball.Referee;
import org.firstinspires.ftc.teamcode.sim.teleop.SimCalibration;
import org.junit.AfterClass;
import org.junit.BeforeClass;
import org.junit.Test;

/** Every stack, among driving agents, gives the same run for the same seed, however fast the host is. */
public class AutonomySimDeterminismTest {
    static final long SEED = 5101L;

    @BeforeClass
    public static void calibrate() {
        SimCalibration.apply();
    }

    @AfterClass
    public static void restore() {
        AutonomySim.restore();
        SimCalibration.restore();
    }

    private static String fingerprint(AutonomySim.Stack stack) {
        AutonomySim.Run a = AutonomySim.autonomous(SEED, AutonomySim.Arena.AGENTS, KineticPort.NONE, null, true, stack);
        a.play();
        AutonomySim.restore();
        Referee ref = a.run.balls.referee();
        ContactJudge j = a.judge;
        return stack + ": pts " + a.points() + ", made " + a.made() + ", TIPs " + ref.tips + ", parked " + ref.parked
                + ", hive " + j.hiveEpisodes + ", contacts " + j.contacts + ", byUs " + j.contactsByUs + ", pins "
                + j.pins + ", G417 " + ref.fouls(Referee.Rule.G417) + ", G420 " + ref.fouls(Referee.Rule.G420)
                + ", G421 " + ref.fouls(Referee.Rule.G421) + ", end (" + a.run.x() + ", " + a.run.y() + ")";
    }

    @Test
    public void aSeedGivesTheSameRunEveryTime() {
        for (AutonomySim.Stack stack : AutonomySim.Stack.values()) {
            String first = fingerprint(stack);
            String second = fingerprint(stack);
            System.out.println("DETERMINISM " + first);
            assertEquals("same seed, same run", first, second);
        }
    }
}
