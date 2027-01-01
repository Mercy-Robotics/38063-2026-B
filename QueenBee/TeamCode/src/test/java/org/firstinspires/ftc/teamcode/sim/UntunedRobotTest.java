package org.firstinspires.ftc.teamcode.sim;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.TuningShadow;
import org.firstinspires.ftc.teamcode.core.HealthReport;
import org.firstinspires.ftc.teamcode.core.KineticPort;
import org.firstinspires.ftc.teamcode.sim.teleop.SimCalibration;
import org.firstinspires.ftc.teamcode.sim.teleop.TeleOpRun;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

/** {@link SimCalibration.Mode#NONE}: the shipped placeholders. The robot refuses and says why. */
public class UntunedRobotTest {
    private static final long SEED = 5101L;

    @Before
    public void untuned() {
        SimCalibration.apply(SimCalibration.Mode.NONE, SEED);
    }

    @After
    public void restore() {
        SimCalibration.restore();
    }

    private static TeleOpRun[] matches() {
        return new TeleOpRun[] {Scenarios.teleopAutoScoreSolo(SEED, KineticPort.NONE),
                Scenarios.teleopManual(SEED + 100, KineticPort.NONE)};
    }

    private static void play(TeleOpRun run) {
        run.init(Scenarios.TELEOP_INIT_S);
        run.start();
        run.playToEnd();
    }

    @Test
    public void itNeverFiresOrPowersTheShovel() {
        for (TeleOpRun run : matches()) {
            run.perLoop(() -> assertFalse(run.name + ": shovel commanded", run.world.shovel.commanded));
            play(run);
            assertEquals(run.name, 0, run.balls.launcher().launches);
        }
    }

    @Test
    public void theDriverStationSaysWhy() {
        // what the hardware build puts on the INIT screen; the sim parts list only their own placeholders
        HealthReport h = new HealthReport();
        h.addConfigLines(new TuningShadow());
        StringBuilder sb = new StringBuilder();
        for (int i = 0; i < h.size(); i++) {
            sb.append(h.get(i).line()).append('\n');
        }
        String lines = sb.toString();
        assertTrue(lines, lines.contains("Shot not calibrated"));
        assertTrue(lines, lines.contains("Hood feedback not measured"));
    }

    /** As the shovel: where an unmeasured map sends a servo is unknown, so a real linkage could stall on a stop. */
    @Test
    public void itSendsNoHoodPositionBeforeTheHoodIsMeasured() {
        TeleOpRun run = matches()[0];
        play(run);
        assertFalse("hood servo sent to " + run.world.hood.position.value + " on a placeholder map",
                run.world.hood.commanded);
    }

    @Test
    public void itSendsNoEscapementPositionBeforeTheOpenStopIsMeasured() {
        TeleOpRun run = matches()[0];
        play(run);
        assertFalse("escapement servo sent to " + run.world.escapement.position.value + " on a placeholder stop",
                run.world.escapement.commanded);
    }
}
