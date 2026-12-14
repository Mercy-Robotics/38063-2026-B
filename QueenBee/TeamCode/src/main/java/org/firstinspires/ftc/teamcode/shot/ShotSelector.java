package org.firstinspires.ftc.teamcode.shot;

import org.firstinspires.ftc.teamcode.config.QbTuning;
import org.firstinspires.ftc.teamcode.core.PortedFrom;
import org.firstinspires.ftc.teamcode.core.SoftLimits;
import org.firstinspires.ftc.teamcode.game.BallType;

/**
 * Picks one of the four shot tables (POLLEN or NECTAR x lift down or raised) from the staged ball's type and the lift height,
 * as spec-shooter.md section 10 asks. UNKNOWN balls use the POLLEN tables. Tables are read from
 * {@link QbTuning.Shooter} on each call, so tuned values apply at once. The hood is clamped inside its 45 to 80 deg
 * stops (45.5 to 79.5, {@link SoftLimits#hoodShotDeg}).
 */
@PortedFrom(value = "skeleton:logic/shooter/ShotSelector.java", retireIn = "M4")
public final class ShotSelector {
    private ShotSelector() {
    }

    public static ShotTable table(BallType type, boolean liftRaised) {
        boolean nectar = type != null && type.isNectar();
        double[][] rows;
        if (nectar) {
            rows = liftRaised ? QbTuning.Shooter.SHOT_TABLE_NECTAR_RAISED : QbTuning.Shooter.SHOT_TABLE_NECTAR;
        } else {
            rows = liftRaised ? QbTuning.Shooter.SHOT_TABLE_RAISED : QbTuning.Shooter.SHOT_TABLE;
        }
        return new ShotTable(rows);
    }

    public static ShotTable.Shot select(BallType type, boolean liftRaised, double rangeIn) {
        ShotTable.Shot s = table(type, liftRaised).lookup(rangeIn);
        double hood = SoftLimits.hoodShotDeg(s.hoodDeg);
        return new ShotTable.Shot(s.rangeIn, hood, s.rpm, s.inRange);
    }

    /** The fire band for a ball type: 2% POLLEN, 3% NECTAR. */
    public static double readyBand(BallType type) {
        return type != null && type.isNectar()
                ? QbTuning.Shooter.READY_BAND_NECTAR : QbTuning.Shooter.READY_BAND_POLLEN;
    }
}
