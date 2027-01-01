package org.firstinspires.ftc.teamcode.sim.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.core.KineticPort;
import org.firstinspires.ftc.teamcode.shot.FireReason;
import org.firstinspires.ftc.teamcode.shot.ShotParams;
import org.firstinspires.ftc.teamcode.sim.Scenarios;
import org.firstinspires.ftc.teamcode.superstructure.SuperState;
import org.junit.Rule;
import org.junit.Test;
import org.junit.rules.ExternalResource;

/** A re-home that takes an obstacle for the stop right after a good tag: that older fix must not let a shot go by it. */
public class UncheckedZeroFiresSimTest {
    private static final long SEED = 5101L;

    @Rule
    public final ExternalResource calibration = SimCalibration.rule();

    @Test
    public void aFixFromBeforeTheReHomeFiresNothing() {
        TeleOpRun run = Scenarios.teleop("unchecked-zero", SEED, Scenarios.teleopOptions(SEED),
                DriverPolicy.idle("AUTO_SCORE", 4), false, 4, KineticPort.NONE);
        RobotState s = run.runner.robot.state();
        // the age limit alone must not be what stops the shot: a re-home here takes longer than its 1.5 s
        ShotParams p = run.runner.robot.shotStep().params();
        p.fixMaxAgeS = 20.0;
        p.fixFullAgeS = 20.0;
        run.init(Scenarios.TELEOP_INIT_S);
        run.start();
        boolean[] ready = {false};
        run.override(new DriverPolicy() {
            @Override
            public String name() {
                return "turnThenFire";
            }

            @Override
            public void init(TeleOpRun r) {
            }

            @Override
            public void decide(TeleOpRun r) {
                if (ready[0]) {
                    r.driver.release("HOLD_FIRE");
                    r.driver.sticks(0.0, 0.0, 0.0);
                } else {
                    r.driver.hold("HOLD_FIRE");
                    // the HIVE is then behind the turret's zero side, near its -200 deg end
                    r.driveTo(1.2, 0.7, Math.toRadians(r.sinceStartS() < 4.0 ? 0.0 : 65.0), 0.6);
                }
            }
        });
        run.play(8.0);
        for (int k = 0; k < 400 && !(s.fire.isBlocked(FireReason.HOLD_FIRE) && onlyHeld(s)); k++) {
            run.play(0.02);
        }
        assertTrue("not ready to fire", onlyHeld(s));
        double deg = Math.toDegrees(run.world.turretRad());
        assertTrue("turret at " + deg, deg < -155.0);
        ready[0] = true;
        run.world.turretObstacle(Math.toRadians(deg + 200.0 - 5.0));
        run.world.turretZeroLoss(Math.toRadians(-70.0));
        run.world.hideTags(10.0);
        boolean[] back = {false};
        run.perLoop(() -> back[0] |= s.sup.turretZeroValid && s.sup.rehome == SuperState.Rehome.VERIFY);
        run.play(6.0);
        assertTrue("no re-home", back[0]);
        assertEquals("fired by the wrong zero", 0, run.balls.launcher().launches);
    }

    private static boolean onlyHeld(RobotState s) {
        for (FireReason r : FireReason.values()) {
            if (r != FireReason.HOLD_FIRE && s.fire.isBlocked(r)) {
                return false;
            }
        }
        return true;
    }
}
