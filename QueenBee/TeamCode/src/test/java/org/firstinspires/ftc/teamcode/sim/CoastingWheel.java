package org.firstinspires.ftc.teamcode.sim;

import org.firstinspires.ftc.teamcode.config.generated.QbConfig;

/** The sim flywheel with its power off, for tests outside this package. */
public final class CoastingWheel {
    private static final double H = 0.001;
    private final FlywheelPlant plant = new FlywheelPlant(null, false);

    public CoastingWheel(double mainRadPerS) {
        plant.motorRadPerS = mainRadPerS / QbConfig.Shooter.MAIN_PER_MOTOR_RATIO;
    }

    public void step(double seconds) {
        for (int i = (int) Math.round(seconds / H); i > 0; i--) {
            plant.step(DrivePlant.V_NOMINAL, H);
        }
    }

    public double mainRadPerS() {
        return plant.mainRadPerS();
    }

    public long counts() {
        return plant.counts;
    }

    public double countsPerS() {
        return plant.countsPerS;
    }
}
