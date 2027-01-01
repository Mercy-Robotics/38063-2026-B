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

import java.util.SplittableRandom;

/**
 * The bench calibration a robot gets before its first match, for the sim plants. The robot's own defaults leave these
 * unmeasured on purpose, so an uncalibrated robot refuses AUTO_SCORE. Always {@link #restore}: the tunables are static.
 * <p>{@link Mode#PERFECT} writes the plant's own values, {@link Mode#BENCH} the same values each off by a measuring
 * error drawn per seed, and {@link Mode#NONE} nothing (the shipped placeholders).
 */
public final class SimCalibration {
    public enum Mode { PERFECT, BENCH, NONE }

    public enum Source { GUESS, DATASHEET, CAD, MEASURED }

    /** One measured value and its error: +/- {@code range}, in its own unit or as a fraction of the value. */
    public enum Value {
        HOOD_SERVO_LOW(0.01, Source.GUESS),      // servo units: two 0.005 tuning steps, the stop found by eye
        HOOD_SERVO_HIGH(0.01, Source.GUESS),     // servo units
        HOOD_FB_V_MIN(0.02, Source.GUESS),       // V, a noisy reading off the Driver Station
        HOOD_FB_V_MAX(0.02, Source.GUESS),       // V
        FLYWHEEL_KS(0.30, Source.GUESS),         // fraction: the voltage where the wheel just turns
        FLYWHEEL_KP(0.50, Source.GUESS),         // fraction: tuned by feel
        TURRET_SPEED(0.05, Source.GUESS),        // fraction: a sweep timed on video
        SHOVEL_STOW_SERVO(0.005, Source.GUESS),  // servo units
        SHOVEL_FB_V_STOW(0.02, Source.GUESS),    // V
        SHOVEL_FB_V_INSERT(0.02, Source.GUESS),  // V
        CMD_TO_RELEASE(0.017, Source.GUESS),     // s: one frame of 60 fps video
        PASS_LEN(0.10, Source.GUESS),            // fraction: a few passes, read once a loop
        WALL_GAIN(0.02, Source.GUESS),           // fraction: a tape measure against the reading
        ETA0_POLLEN(0.02, Source.GUESS),         // fraction: exit speed from video
        ETA0_NECTAR(0.02, Source.GUESS),         // fraction
        DALPHA_POLLEN(1.0, Source.GUESS),        // deg: launch angle from video
        DALPHA_NECTAR(1.0, Source.GUESS),        // deg
        DPSI(1.0, Source.GUESS);                 // deg: where the shots land sideways

        public final double range;
        public final Source source;

        Value(double range, Source source) {
            this.range = range;
            this.source = source;
        }
    }

    private static final double SIM_FB_V_FULL = 3.3;
    private static final long BENCH_SALT = 0x2BE7C4A11L;

    private static TuningSnapshot saved;
    private static Mode mode = Mode.PERFECT;
    /** Each value's error as a share of its range, -1 to 1. */
    private static final double[] off = new double[Value.values().length];

    private SimCalibration() {
    }

    private static double err(Value v) {
        return off[v.ordinal()] * v.range;
    }

    /** PERFECT on top of whatever the test has already set. */
    public static void apply() {
        java.util.Arrays.fill(off, 0.0);
        write(Mode.PERFECT);
    }

    /** {@code seed} draws the BENCH errors; the other modes ignore it. Starts from the shipped values every time. */
    public static void apply(Mode m, long seed) {
        SplittableRandom r = new SplittableRandom(seed ^ BENCH_SALT);
        for (int i = 0; i < off.length; i++) {
            off[i] = m == Mode.BENCH ? r.nextDouble(-1.0, 1.0) : 0.0;
        }
        restore();
        write(m);
    }

    /** PERFECT except {@code one}, off by {@code share} of its range: what that single error costs. */
    public static void applyOneOff(Value one, double share) {
        java.util.Arrays.fill(off, 0.0);
        off[one.ordinal()] = share;
        restore();
        write(Mode.BENCH);
    }

    private static void write(Mode m) {
        if (saved == null) {
            saved = TuningSnapshot.take();
        }
        mode = m;
        if (m == Mode.NONE) {
            TuningShadow.bump();
            return;
        }
        QbTuning.Shot.CAL_STAGE = ShotParams.STAGE_C2;
        QbTuning.Hood.SERVO_AT_LOW_STOP = err(Value.HOOD_SERVO_LOW);
        QbTuning.Hood.SERVO_AT_HIGH_STOP = 1.0 + err(Value.HOOD_SERVO_HIGH);
        QbTuning.Hood.FB_V_AT_MIN = Math.max(1e-6, err(Value.HOOD_FB_V_MIN)); // the map needs both volts positive
        QbTuning.Hood.FB_V_AT_MAX = SIM_FB_V_FULL + err(Value.HOOD_FB_V_MAX);
        QbTuning.Shooter.KS = 0.17 * (1.0 + err(Value.FLYWHEEL_KS));   // the sim plant's friction (V)
        QbTuning.Shooter.KP = 0.05 * (1.0 + err(Value.FLYWHEEL_KP));
        QbTuning.Shovel.STOW_SERVO_POS = ShovelPlant.STOW_SERVO_POS + err(Value.SHOVEL_STOW_SERVO);
        QbTuning.Turret.FREE_DEG_PER_S = 1.1 * QbConfig.Turret.SERVO_TOP_SPEED_DEG_PER_S // the fastest sim plant
                * (1.0 + err(Value.TURRET_SPEED));
        // the sim gate opens at 120 deg of a 0.30 s turn, then the ball leaves the column 85 mm later
        // and climbs 113 mm to the wheels with the lift down
        double v = QbConfig.Indexer.BALL_SPEED_MPS * IndexerOutputs.MAX_FORWARD_V / 12.0;
        double release = 0.1 + 0.085 / v + 2.0 * 0.113 / (v + Math.sqrt(v * v - 2.0 * 9.81 * 0.113));
        QbTuning.Shot.CMD_TO_RELEASE_POLLEN_S = release + err(Value.CMD_TO_RELEASE);
        QbTuning.Shot.CMD_TO_RELEASE_NECTAR_S = release + err(Value.CMD_TO_RELEASE);
        if (m == Mode.BENCH) {
            // the balls fly with the shipped shot calibration, so that is the true value
            ShotParams truth = new ShotParams();
            QbTuning.Shot.ETA0_POLLEN = truth.eta0Pollen * (1.0 + err(Value.ETA0_POLLEN));
            QbTuning.Shot.ETA0_NECTAR = truth.eta0Nectar * (1.0 + err(Value.ETA0_NECTAR));
            QbTuning.Shot.DALPHA_POLLEN_DEG = err(Value.DALPHA_POLLEN);
            QbTuning.Shot.DALPHA_NECTAR_DEG = err(Value.DALPHA_NECTAR);
            QbTuning.Shot.DPSI_DEG = err(Value.DPSI);
        }
        // one ball measures about two loops of lane travel; NECTAR adds its larger diameter
        double ticksPerS = new Indexer(null).freeCountsPerS;
        double pollen = 2.0 * SimTiming.IDEAL_PERIOD_NS * 1e-9 * IndexerOutputs.MAX_FORWARD_V / 12.0 * ticksPerS;
        QbTuning.Count.PASS_LEN_POLLEN_TICKS = pollen * (1.0 + err(Value.PASS_LEN));
        QbTuning.Count.PASS_LEN_NECTAR_TICKS = (pollen + (FieldConfig.PIECE_NECTAR_DIAMETER_M
                - FieldConfig.PIECE_POLLEN_DIAMETER_M) * ticksPerS / QbConfig.Indexer.BALL_SPEED_MPS)
                * (1.0 + err(Value.PASS_LEN));
        TuningShadow.bump();
    }

    /** After {@link #apply}: the wall lasers' gain of the sim plant (1 V per m). */
    public static void wallLasers() {
        if (mode == Mode.NONE) {
            return;
        }
        for (int f = 1; f < QbTuning.Loc.WALL_GAIN.length; f++) {
            QbTuning.Loc.WALL_GAIN[f] = 1000.0 * (1.0 + err(Value.WALL_GAIN));
        }
        TuningShadow.bump();
    }

    /** After {@link #apply}: the shovel's feedback volts and its bench test, which a FLOWER pull needs. */
    public static void shovel() {
        if (mode == Mode.NONE) {
            return;
        }
        QbTuning.Shovel.FB_V_AT_STOW = ShovelPlant.voltsAtServo(0.0) + err(Value.SHOVEL_FB_V_STOW);
        QbTuning.Shovel.FB_V_AT_INSERT = ShovelPlant.voltsAtServo(
                (ShovelPlant.STOW_ALPHA_DEG - ShovelPlant.INSERT_ALPHA_DEG) / ShovelPlant.SHAFT_PER_SERVO)
                + err(Value.SHOVEL_FB_V_INSERT);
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
