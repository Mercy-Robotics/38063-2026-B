package org.firstinspires.ftc.teamcode.sim;

import static org.junit.Assert.assertEquals;

import org.firstinspires.ftc.teamcode.config.QbTuning;
import org.firstinspires.ftc.teamcode.config.TuningSnapshot;
import org.firstinspires.ftc.teamcode.shot.ShotParams;
import org.firstinspires.ftc.teamcode.sim.ball.BallLaunch;
import org.firstinspires.ftc.teamcode.sim.shot.ShotTruthWorld;
import org.junit.Test;

/** A mistuned robot must not move the plant's truth, or a tuning error would cost nothing. */
public class TuningTruthTest {
    @Test
    public void theBallsDoNotFollowTheRobotsShotTuning() {
        TuningSnapshot s = TuningSnapshot.take();
        try {
            QbTuning.Shot.ETA0_POLLEN = 0.70;
            QbTuning.Shot.DALPHA_NECTAR_DEG = 3.0;
            QbTuning.Shot.DPSI_DEG = 3.0;
            ShotTruthWorld w = new BallLaunch(ShotTruthWorld.Kind.NOMINAL, 1L).truth;
            assertEquals(new ShotParams().eta0Pollen, w.robot.eta0[0], 0.0);
            assertEquals(0.0, w.dAlphaRad[1], 0.0);
            assertEquals(0.0, w.dPsiRad, 0.0);
        } finally {
            s.restore();
        }
    }

    @Test
    public void theShovelPlantDoesNotFollowTheRobotsStowPosition() {
        TuningSnapshot s = TuningSnapshot.take();
        try {
            double volts = ShovelPlant.voltsAtServo(0.0);
            QbTuning.Shovel.STOW_SERVO_POS = 0.80;
            assertEquals(volts, ShovelPlant.voltsAtServo(0.0), 0.0);
        } finally {
            s.restore();
        }
    }
}
