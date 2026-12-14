package org.firstinspires.ftc.teamcode.superstructure;

import org.firstinspires.ftc.teamcode.config.QbTuning.Count;
import org.firstinspires.ftc.teamcode.core.PortedFrom;
import org.firstinspires.ftc.teamcode.game.BallType;

/**
 * S1 pass length in L1 encoder travel (proposal/sensors.md "Entry", rule 4). S1 sits on the section L1 drives, so the indexer
 * encoder travel between the S1 rising and falling edges is the pass length. Two touching balls make one long pass: if it is
 * longer than {@link Count#DOUBLE_PASS_FACTOR} times the bench-measured single-ball length for the type, the falling edge adds
 * one more ball ({@link BallCounter#onDoublePass()}).
 * <p>
 * Only passes that counted (or used a token) are measured. A pass the resting rule already marked as used never adds a count.
 * Limit: a pass pushed by the roller while L1 is stopped shows little travel, so two touching balls in that case still count as
 * one; the resting rule and the intake over-current rule are the backup. Pure Java.
 */
@PortedFrom("skeleton:logic/indexer/PassMeter.java")
public final class PassMeter {
    private boolean open;
    private double startTicks;
    private BallType type = BallType.UNKNOWN;
    private boolean used;

    /** An S1 rising edge at this indexer encoder reading. {@code measure} is false for passes that did not count. */
    public void onRise(double ticks, BallType type, boolean measure) {
        open = measure;
        startTicks = ticks;
        this.type = type == null ? BallType.UNKNOWN : type;
        used = false;
    }

    /** The resting rule fired on this pass: its falling edge must not add a count. */
    public void markUsed() {
        used = true;
    }

    /** The pass length (ticks) so far, NaN if no pass is open. */
    public double travel(double ticks) {
        return open ? Math.abs(ticks - startTicks) : Double.NaN;
    }

    /** The single-ball pass length for a type (NECTAR is bigger; UNKNOWN uses the POLLEN length, the low and safe side). */
    public static double singleLength(BallType type) {
        return type != null && type.isNectar() ? Count.PASS_LEN_NECTAR_TICKS : Count.PASS_LEN_POLLEN_TICKS;
    }

    /** An S1 falling edge. Returns true if the pass was two touching balls (add one). */
    public boolean onFall(double ticks) {
        if (!open) {
            return false;
        }
        open = false;
        if (used) {
            return false;
        }
        return Math.abs(ticks - startTicks) > Count.DOUBLE_PASS_FACTOR * singleLength(type);
    }
}
