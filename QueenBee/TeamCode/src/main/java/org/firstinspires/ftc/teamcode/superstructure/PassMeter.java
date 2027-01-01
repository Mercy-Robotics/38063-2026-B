package org.firstinspires.ftc.teamcode.superstructure;

import org.firstinspires.ftc.teamcode.config.Tunables;
import org.firstinspires.ftc.teamcode.config.TuningView;
import org.firstinspires.ftc.teamcode.config.generated.FieldConfig;
import org.firstinspires.ftc.teamcode.config.generated.QbConfig;
import org.firstinspires.ftc.teamcode.game.BallType;
import org.firstinspires.ftc.teamcode.subsystems.Indexer;
import org.firstinspires.ftc.teamcode.subsystems.Intake;

/**
 * The length of an S1 pass in lane-roller encoder travel. Touching balls make one long pass: the first ball is the
 * window plus the sensor's sample period, and each ball after it adds one ball diameter of travel. Either roller can
 * slip under a ball the other one holds, so the smaller travel counts; S2 is the backup.
 *
 * <p>The balls are hollow with holes, so S1 can lose a ball for a moment. Two centers are never closer than a diameter:
 * a ball seen again within half of one, from the pass's start or from the last sight, is the same ball.
 */
public final class PassMeter {
    /** Single-ball pass length (counts). MEASURE */
    public double passLenPollenTicks = 43.0;
    public double passLenNectarTicks = 55.0;
    /** The same single pass in intake-roller travel (counts). MEASURE */
    public double passLenIntakeTicks = 65.0;
    /** Lane travel per ball diameter (counts), from the CAD ball speed. VERIFY */
    public double ticksPerM = new Indexer(null).freeCountsPerS / QbConfig.Indexer.BALL_SPEED_MPS;
    public double intakeTicksPerM = new Intake(null).freeCountsPerS / QbConfig.Intake.ROLLER_SURFACE_SPEED_MPS;

    private static final String[] NAMES = {"Count.PASS_LEN_POLLEN_TICKS", "Count.PASS_LEN_NECTAR_TICKS"};
    private final Tunables tunables = new Tunables(NAMES);
    private boolean open;
    private double startTicks = Double.NaN;
    private double startIntake;
    private double seenTicks = Double.NaN;
    private double seenIntake = Double.NaN;

    public void fill(TuningView v) {
        if (tunables.use(v)) {
            passLenPollenTicks = tunables.get(0, passLenPollenTicks);
            passLenNectarTicks = tunables.get(1, passLenNectarTicks);
        }
    }

    /** S1 sees a ball now. */
    public void seen(double ticks, double intakeTicks) {
        seenTicks = ticks;
        seenIntake = intakeTicks;
    }

    /** A pass starts: true when it is the last pass's ball again, which then goes on. */
    public boolean resume(double ticks, double intakeTicks) {
        open = near(ticks - seenTicks, intakeTicks - seenIntake) || near(ticks - startTicks, intakeTicks - startIntake);
        return open;
    }

    /** Neither roller can have moved a ball half a diameter (false when NaN). */
    private boolean near(double lane, double intake) {
        return Math.max(Math.abs(lane) / ticksPerM, Math.abs(intake) / intakeTicksPerM)
                < 0.5 * FieldConfig.PIECE_POLLEN_DIAMETER_M;
    }

    public void onStart(double ticks, double intakeTicks) {
        open = !Double.isNaN(ticks);
        startTicks = ticks;
        startIntake = intakeTicks;
    }

    /** UNKNOWN uses the POLLEN length. */
    public double singleLength(BallType type) {
        return type != null && type.isNectar() ? passLenNectarTicks : passLenPollenTicks;
    }

    /** The balls in the pass so far: one, and one more per diameter of travel past the first ball's length. */
    public int count(double ticks, double intakeTicks, BallType type) {
        if (!open) {
            return 1;
        }
        double diameterM = type != null && type.isNectar() ? FieldConfig.PIECE_NECTAR_DIAMETER_M
                : FieldConfig.PIECE_POLLEN_DIAMETER_M;
        double more = (Math.abs(ticks - startTicks) - singleLength(type)) / (diameterM * ticksPerM);
        double pushed = (Math.abs(intakeTicks - startIntake) - passLenIntakeTicks) / (diameterM * intakeTicksPerM);
        if (pushed < more) { // not when NaN
            more = pushed;
        }
        return 1 + Math.max(0, (int) Math.floor(more + nextBallFrac)); // NaN gives 0
    }

    public int onEnd(double ticks, double intakeTicks, BallType type) {
        int n = count(ticks, intakeTicks, type);
        open = false;
        return n;
    }

    /** Closes the pass; the next start is a new ball. */
    public void reset() {
        open = false;
        startTicks = Double.NaN;
        seenTicks = Double.NaN;
    }

    /** A further ball counts from {@code 1 - nextBallFrac} of its diameter on: more than half counts a doubtful one. */
    public double nextBallFrac = 0.5;

    public boolean open() {
        return open;
    }
}
