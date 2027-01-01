package org.firstinspires.ftc.teamcode.sim.teleop;

import org.firstinspires.ftc.teamcode.config.TuningSnapshot;
import org.junit.rules.ExternalResource;
import org.firstinspires.ftc.teamcode.shot.ShotParams;
import org.firstinspires.ftc.teamcode.config.QbTuning;
import org.firstinspires.ftc.teamcode.config.TuningShadow;
import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.io.IndexerOutputs;
import org.firstinspires.ftc.teamcode.sim.ShovelPlant;
import org.firstinspires.ftc.teamcode.sim.SimTiming;
import org.firstinspires.ftc.teamcode.subsystems.Indexer;

/**
 * The bench calibration a robot gets before its first match, for the sim plants. The robot's own defaults leave these
 * unmeasured on purpose, so an uncalibrated robot refuses AUTO_SCORE. Always {@link #restore}: the tunables are static.
 */
public final class SimCalibration {
    private static final double SIM_FB_V_FULL = 3.3;

    private static TuningSnapshot saved;

    private SimCalibration() {
    }

    public static void apply() {
        if (saved == null) {
            saved = TuningSnapshot.take();
        }
        QbTuning.Shot.CAL_STAGE = ShotParams.STAGE_C2;
        QbTuning.Indexer.DIRECTION_VERIFIED = true;
        QbTuning.Hood.SERVO_AT_LOW_STOP = 0.0;
        QbTuning.Hood.SERVO_AT_HIGH_STOP = 1.0;
        QbTuning.Hood.FB_V_AT_MIN = 1e-6;   // the feedback map needs both volts positive
        QbTuning.Hood.FB_V_AT_MAX = SIM_FB_V_FULL;
        QbTuning.Shooter.KS = 0.17;   // the sim plant's friction (V)
        QbTuning.Shooter.KP = 0.05;
        QbTuning.Shovel.STOW_SERVO_POS = 0.93; // any measured value: the placeholder is never powered
        QbTuning.Turret.FREE_DEG_PER_S = 1.1 * QbConfig.Turret.SERVO_TOP_SPEED_DEG_PER_S; // the fastest sim plant
        // the sim gate opens at 120 deg of a 0.30 s turn, then the ball leaves the column 85 mm later
        // and climbs 113 mm to the wheels with the lift down
        double v = QbConfig.Indexer.BALL_SPEED_MPS * IndexerOutputs.MAX_FORWARD_V / 12.0;
        double release = 0.1 + 0.085 / v + 2.0 * 0.113 / (v + Math.sqrt(v * v - 2.0 * 9.81 * 0.113));
        QbTuning.Shot.CMD_TO_RELEASE_POLLEN_S = release;
        QbTuning.Shot.CMD_TO_RELEASE_NECTAR_S = release;
        // one ball measures about two loops of lane travel; NECTAR adds its larger diameter
        double ticksPerS = new Indexer(null).freeCountsPerS;
        double pollen = 2.0 * SimTiming.IDEAL_PERIOD_NS * 1e-9 * IndexerOutputs.MAX_FORWARD_V / 12.0 * ticksPerS;
        QbTuning.Count.PASS_LEN_POLLEN_TICKS = pollen;
        QbTuning.Count.PASS_LEN_NECTAR_TICKS = pollen + (FieldConfig.PIECE_NECTAR_DIAMETER_M
                - FieldConfig.PIECE_POLLEN_DIAMETER_M) * ticksPerS / QbConfig.Indexer.BALL_SPEED_MPS;
        TuningShadow.bump();
    }

    /** After {@link #apply}: the wall lasers' gain of the sim plant (1 V per m). */
    public static void wallLasers() {
        for (int f = 1; f < QbTuning.Loc.WALL_GAIN.length; f++) {
            QbTuning.Loc.WALL_GAIN[f] = 1000.0;
        }
        TuningShadow.bump();
    }

    /** After {@link #apply}: the shovel's feedback volts and its bench test, which a FLOWER pull needs. */
    public static void shovel() {
        QbTuning.Shovel.FB_V_AT_STOW = ShovelPlant.voltsAtServo(0.0);
        QbTuning.Shovel.FB_V_AT_INSERT = ShovelPlant.voltsAtServo(
                (ShovelPlant.STOW_ALPHA_DEG - ShovelPlant.INSERT_ALPHA_DEG) / ShovelPlant.SHAFT_PER_SERVO);
        QbTuning.Shovel.PULL_BENCH_PASSED = true;
        TuningShadow.bump();
    }

    public static void restore() {
        if (saved != null) {
            saved.restore();
            saved = null;
            TuningShadow.bump();
        }
    }

    /** Applies the calibration around each test. */
    public static ExternalResource rule() {
        return new ExternalResource() {
            @Override
            protected void before() {
                SimCalibration.apply();
            }

            @Override
            protected void after() {
                SimCalibration.restore();
            }
        };
    }
}
